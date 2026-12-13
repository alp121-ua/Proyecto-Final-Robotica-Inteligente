#!/usr/bin/env python3
"""Genera worlds/escenario3.sdf: el almacén con peatones caminando por los pasillos.

Parte de escenario1.sdf (almacén + peatón que cruza el pasillo central), quita
su actor y mete los de RUTAS. Antes de escribir comprueba sobre el mapa que
cada ruta pasa por zona libre con al menos MARGEN metros a cualquier obstáculo.

Uso (desde la raíz del repo, no necesita ROS):
    python3 tools/generar_escenario3.py
Para añadir o mover peatones, edita RUTAS y vuelve a ejecutarlo.
"""
import math
import os
import re
import sys

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
MAPA = os.path.join(ROOT, 'maps', 'mapa_laboratorio')
MARGEN = 0.6            # m libres alrededor de la ruta (cuerpo + holgura)
SKIN = 'https://fuel.gazebosim.org/1.0/Mingfei/models/actor/tip/files/meshes/walk.dae'

# Operarios: van más despacio que una persona con prisa (0.45 m/s; el robot va
# a 0.26 m/s como máximo) y se paran PAUSA s en cada extremo, como si cogieran
# material. Casi todos CRUZAN los pasillos de lado a lado, para que el robot
# los vea venir de frente o de lado: en Gazebo los actores no esquivan al
# robot, y uno que le alcanzara por detrás (donde no mira la cámara) lo
# atravesaría.
VELOCIDAD = 0.45
PAUSA = 4.0

# nombre: (velocidad m/s, retardo inicial s, [(x, y), ...]).
# Cada peatón recorre la ruta de ida y vuelta (ping-pong) en bucle.
# Las rutas cruzan los caminos hacia los destinos del semantic_map, pero
# pasan a más de 1 m de cada destino para no ocuparlo.
RUTAS = {
    # pasillo central (ruta a pasillo_central): tres cruces a distintas alturas
    'peaton_cruce_central': (VELOCIDAD, 0.0, [(4.0, -14.3), (-0.4, -14.1)]),
    'peaton_cruce_central_norte': (VELOCIDAD, 0.0, [(-0.5, -8.0), (4.1, -8.0)]),
    'peaton_cruce_central_sur': (VELOCIDAD, 0.0, [(4.1, -18.0), (-0.5, -18.0)]),
    # por delante de las estanterías grandes (salida de la base hacia el sur)
    'peaton_frente_estanterias': (VELOCIDAD, 0.0, [(-6.0, -3.2), (4.0, -3.2)]),
    # zona abierta del este (ruta a zona_carga)
    'peaton_este': (VELOCIDAD, 0.0, [(7.6, -10.5), (13.6, -10.5)]),
    # entre la base y la estantería del medio (rutas hacia el norte)
    'peaton_central_norte': (VELOCIDAD, 0.0, [(-9.0, 5.5), (6.0, 5.5)]),
    # pasillo superior (ruta a pasillo_izquierdo)
    'peaton_pasillo_superior': (VELOCIDAD, 0.0, [(2.0, 11.2), (2.0, 16.3)]),
    # pasillo oeste
    'peaton_oeste': (VELOCIDAD, 0.0, [(-14.4, -9.0), (-11.0, -9.0)]),
    # franja norte (ruta a zona_norte)
    'peaton_norte': (VELOCIDAD, 0.0, [(9.0, 19.8), (9.0, 24.3)]),
}


def leer_mapa():
    meta = {}
    with open(MAPA + '.yaml') as f:
        for line in f:
            if ':' in line:
                k, v = line.split(':', 1)
                meta[k.strip()] = v.strip()
    res = float(meta['resolution'])
    ox, oy = [float(t) for t in meta['origin'].strip('[]').split(',')[:2]]
    with open(MAPA + '.pgm', 'rb') as f:
        data = f.read()
    # cabecera P5: magic, ancho, alto, maxval (puede haber comentarios)
    tokens, i = [], 0
    while len(tokens) < 4:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':
            while data[i:i + 1] != b'\n':
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        tokens.append(data[i:j])
        i = j
    w, h = int(tokens[1]), int(tokens[2])
    pix = data[i + 1:i + 1 + w * h]
    return pix, w, h, res, ox, oy


def comprobar(rutas):
    pix, w, h, res, ox, oy = leer_mapa()
    r = int(math.ceil(MARGEN / res))
    ocupadas = {(i % w, i // w) for i, p in enumerate(pix) if p < 100}
    errores = []
    for nombre, (_, _, pts) in rutas.items():
        for (x1, y1), (x2, y2) in zip(pts, pts[1:]):
            n = max(2, int(math.dist((x1, y1), (x2, y2)) / res))
            for k in range(n + 1):
                x = x1 + (x2 - x1) * k / n
                y = y1 + (y2 - y1) * k / n
                c, f = int((x - ox) / res), int(h - (y - oy) / res)
                cerca = any((c + dc, f + df) in ocupadas
                            for dc in range(-r, r + 1) for df in range(-r, r + 1)
                            if dc * dc + df * df <= r * r)
                if cerca:
                    errores.append(f'{nombre}: ({x:.2f}, {y:.2f}) a menos de {MARGEN} m de un obstáculo')
                    break
    return errores


def actor_xml(nombre, v, delay, pts, pausa=None):
    pausa = PAUSA if pausa is None else pausa
    ida = pts + pts[-2::-1]          # ping-pong: A B C B A
    extremos = {0, len(pts) - 1, len(ida) - 1}
    wps, t = [], delay
    yaw_prev = None
    for k, ((x1, y1), (x2, y2)) in enumerate(zip(ida, ida[1:])):
        yaw = math.atan2(y2 - y1, x2 - x1)
        if yaw_prev is not None:
            # parado en el extremo (cogiendo material) o girándose en una esquina
            t += pausa if k in extremos else 0.8
        wps.append((t, x1, y1, yaw))
        t += math.dist((x1, y1), (x2, y2)) / v
        wps.append((t, x2, y2, yaw))
        yaw_prev = yaw
    # pausa al volver al punto de partida antes de repetir el bucle
    wps.append((t + pausa, ida[-1][0], ida[-1][1], yaw_prev))
    lines = [f'    <actor name="{nombre}">',
             f'      <skin><filename>{SKIN}</filename></skin>',
             '      <animation name="walking">',
             f'        <filename>{SKIN}</filename>',
             '        <interpolate_x>true</interpolate_x>',
             '      </animation>',
             '      <script>',
             '        <loop>true</loop>',
             f'        <delay_start>{delay:.1f}</delay_start>',
             '        <auto_start>true</auto_start>',
             '        <trajectory id="0" type="walking">']
    t0 = wps[0][0]
    for t, x, y, yaw in wps:
        lines.append(f'          <waypoint><time>{t - t0:.2f}</time>'
                     f'<pose>{x:.2f} {y:.2f} 1.0 0 0 {yaw:.3f}</pose></waypoint>')
    lines += ['        </trajectory>', '      </script>', '    </actor>']
    return '\n'.join(lines)


def main():
    errores = comprobar(RUTAS)
    if errores:
        print('Rutas que chocan con el mapa:\n  ' + '\n  '.join(errores))
        return 1
    with open(os.path.join(ROOT, 'worlds', 'escenario1.sdf'), encoding='utf-8') as f:
        sdf = f.read()
    sdf = re.sub(r"<world\s+name\s*=\s*['\"]escenario1['\"]", "<world name='escenario3'", sdf)
    sdf = re.sub(r'\s*<actor name="peaton_1">.*?</actor>', '', sdf, flags=re.S)
    actores = '\n'.join(actor_xml(n, v, d, p) for n, (v, d, p) in RUTAS.items())
    cabecera = ('\n    <!-- Escenario 3: almacen en hora punta. Generado con '
                'tools/generar_escenario3.py -->\n')
    sdf = sdf.replace('</world>', cabecera + actores + '\n  </world>', 1)
    out = os.path.join(ROOT, 'worlds', 'escenario3.sdf')
    with open(out, 'w', encoding='utf-8') as f:
        f.write(sdf)
    print(f'{out}: {len(RUTAS)} peatones, todas las rutas a >= {MARGEN} m de obstáculos')
    return 0


if __name__ == '__main__':
    sys.exit(main())
