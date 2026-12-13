#!/usr/bin/env python3
"""Evalúa el parser NLI sobre config/nli_eval.yaml y muestra la tasa de acierto.

Uso:
    ros2 run robotica_inteligente nli_eval            # solo reglas
    ros2 run robotica_inteligente nli_eval --llm      # LLM + reglas de respaldo
    ros2 run robotica_inteligente nli_eval --llm --salida ~/ros2_ws/metricas
"""
import argparse
import os
import sys
import time
from datetime import datetime

import yaml

from robotica_inteligente.utils.llm import LlmParser, interpret
from robotica_inteligente.utils.nlu import CommandParser, ParseResult
from robotica_inteligente.utils.semantic_map import (default_semantic_map_path,
                                                     load_semantic_map)


def default_eval_path():
    return os.path.join(os.path.dirname(default_semantic_map_path()), 'nli_eval.yaml')


def evaluate(parser, cases, llm=None, mode=None):
    """mode: 'reglas', 'llm' (solo el modelo) o 'hibrido' (LLM + verificación por reglas)."""
    mode = mode or ('hibrido' if llm else 'reglas')
    ok_intent = ok_full = ok_mods = 0
    failures, methods, times = [], {}, []
    for c in cases:
        t0 = time.perf_counter()
        if mode == 'reglas':
            res = parser.parse(c['texto'])
        elif mode == 'llm':
            res = llm.parse(c['texto']) or ParseResult(intent='sin_respuesta', method='llm')
            res.dock = parser.parse(c['texto']).dock      # "cargar" siempre por reglas
        else:
            res = interpret(c['texto'], parser, llm)
        times.append(time.perf_counter() - t0)
        methods[res.method] = methods.get(res.method, 0) + 1
        exp_dest = list(c.get('destinos', []))
        exp_avoid = bool(c.get('evitar', False))
        exp_dock = bool(c.get('cargar', False))
        i_ok = res.intent == c['intent']
        f_ok = i_ok and res.destinations == exp_dest
        m_ok = res.avoid_people == exp_avoid and res.dock == exp_dock
        ok_intent += i_ok
        ok_full += f_ok
        ok_mods += m_ok
        if not (f_ok and m_ok):
            failures.append((c['texto'], c['intent'], exp_dest, exp_avoid, exp_dock, res))
    n = len(cases)
    times.sort()
    return {
        'n': n,
        'acc_intent': ok_intent / n,
        'acc_completa': ok_full / n,
        'acc_modificadores': ok_mods / n,
        'metodos': methods,
        't_mediana_ms': 1000 * times[n // 2],
        't_max_ms': 1000 * times[-1],
        'fallos': failures,
    }


def _print(name, r, show_failures):
    print(f'\n== {name}: {r["n"]} órdenes | método usado: {r["metodos"]}')
    print(f'Acierto intención:              {100 * r["acc_intent"]:.1f} %')
    print(f'Acierto intención + destinos:   {100 * r["acc_completa"]:.1f} %')
    print(f'Acierto evitar peatones/cargar: {100 * r["acc_modificadores"]:.1f} %')
    print(f'Tiempo por orden: mediana {r["t_mediana_ms"]:.0f} ms, máximo {r["t_max_ms"]:.0f} ms')
    if show_failures:
        for texto, intent, dest, avoid, dock, res in r['fallos']:
            print(f'  FALLO "{texto}": esperado {intent} {dest} evitar={avoid} cargar={dock} '
                  f'-> obtenido {res.intent} {res.destinations} evitar={res.avoid_people} '
                  f'cargar={res.dock} ({res.method})')


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--casos', default=None, help='YAML de evaluación')
    ap.add_argument('--mapa', default=None, help='semantic_map.yaml')
    ap.add_argument('--llm', action='store_true', help='usar el LLM (Ollama) además de reglas')
    ap.add_argument('--llm-url', default='http://localhost:11434')
    ap.add_argument('--llm-model', default='qwen2.5:3b')
    ap.add_argument('--llm-timeout', type=float, default=15.0)
    ap.add_argument('--salida', default=None,
                    help='carpeta donde guardar la tabla (evaluacion_lenguaje_<fecha>.md)')
    args, _ = ap.parse_known_args(argv)

    _, locations = load_semantic_map(args.mapa)
    parser = CommandParser(locations)
    with open(args.casos or default_eval_path()) as f:
        cases = yaml.safe_load(f)['casos']

    llm = None
    if args.llm:
        llm = LlmParser(locations, args.llm_url, args.llm_model, args.llm_timeout)
        ok, msg = llm.ensure_server()
        print(msg)
        if not ok or not llm.has_model():
            print(f'Sin LLM disponible ({args.llm_model}); se evalúan solo las reglas.')
            llm = None
        else:
            print(f'Cargando {args.llm_model}...')
            llm.warmup()

    para = [c for c in cases if c.get('parafrasis')]
    modes = [('reglas', 'Solo reglas')]
    if llm is not None:
        modes += [('llm', f'Solo LLM ({args.llm_model})'),
                  ('hibrido', 'LLM + reglas (lo que usa el robot)')]
    tabla = []
    for mode, name in modes:
        r = evaluate(parser, cases, llm, mode)
        rp = evaluate(parser, para, llm, mode) if para else None
        _print(name, r, mode == modes[-1][0])
        tabla.append((name, r, rp))
    lines = ['| Método | Acierto total | Acierto en paráfrasis | Tiempo mediano |',
             '|---|---|---|---|']
    for name, r, rp in tabla:
        pp = f'{100 * rp["acc_completa"]:.0f} %' if rp else '-'
        lines.append(f'| {name} | {100 * r["acc_completa"]:.1f} % | {pp} | '
                     f'{r["t_mediana_ms"]:.0f} ms |')
    print('\n' + '\n'.join(lines))
    ok = not tabla[-1][1]['fallos']
    if args.salida:
        out = os.path.expanduser(args.salida)
        os.makedirs(out, exist_ok=True)
        path = os.path.join(out, f'evaluacion_lenguaje_{datetime.now():%Y%m%d_%H%M%S}.md')
        fallos = [f'- "{t}": esperado {i} {d}, obtenido {res.intent} {res.destinations} '
                  f'({res.method})' for t, i, d, _, _, res in tabla[-1][1]['fallos']]
        with open(path, 'w') as f:
            f.write(f'# Evaluación del lenguaje natural ({datetime.now():%Y-%m-%d %H:%M})\n\n'
                    f'{len(cases)} órdenes de config/nli_eval.yaml ({len(para)} paráfrasis).\n\n'
                    + '\n'.join(lines) + '\n\nFallos del último método:\n\n'
                    + ('\n'.join(fallos) or '- ninguno') + '\n')
        print(f'Guardado en {path}')
    if llm is not None:
        llm.stop_server()
    if not ok:
        print('\n(Hay fallos: revisa la lista de arriba.)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
