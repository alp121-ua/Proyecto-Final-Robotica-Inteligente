#!/usr/bin/env python3
"""Genera las figuras de la memoria a partir de los datos del repositorio.

Uso (desde la raíz del repo, no necesita ROS):
    python3 informe/scripts/generar_figuras.py

Lee maps/, config/, tools/generar_escenario3.py y resultados/, y escribe los
PDF en informe/figuras/.
"""
import csv
import importlib.util
import os
import statistics as st

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402
from PIL import Image  # noqa: E402

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
OUT = os.path.join(ROOT, 'informe', 'figuras')
RES = os.path.join(ROOT, 'resultados')

plt.rcParams.update({'font.size': 9, 'font.family': 'serif', 'axes.spines.top': False,
                     'axes.spines.right': False, 'savefig.bbox': 'tight'})
AZUL, NARANJA, GRIS = '#2f5d8a', '#d9822b', '#8c8c8c'


def mapa_escenario():
    """Mapa SLAM con los 7 lugares y los cruces de los 9 operarios.

    Se dibuja girado como en RViz (y hacia la izquierda, x hacia arriba) para
    que coincida con las capturas.
    """
    with open(os.path.join(ROOT, 'maps', 'mapa_laboratorio.yaml')) as f:
        meta = yaml.safe_load(f)
    img = np.array(Image.open(os.path.join(ROOT, 'maps', meta['image'])).convert('L'), float)
    res, (ox, oy, _) = meta['resolution'], meta['origin']
    h, w = img.shape
    # filas de la imagen: de y máx (arriba) a y mín; columnas: x creciente
    x_ext = (ox, ox + w * res)
    y_ext = (oy, oy + h * res)
    rot = np.rot90(img, k=1)          # columnas -> filas: x hacia arriba
    rot = np.fliplr(rot)              # y creciente hacia la izquierda
    fig, ax = plt.subplots(figsize=(7.2, 4.6))
    ax.imshow(rot, cmap='gray', vmin=0, vmax=255,
              extent=(y_ext[0], y_ext[1], x_ext[0], x_ext[1]), origin='lower')
    ax.set_xlim(y_ext[1], y_ext[0])

    spec = importlib.util.spec_from_file_location(
        'gen3', os.path.join(ROOT, 'tools', 'generar_escenario3.py'))
    gen3 = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(gen3)
    for i, (_, (_, _, pts)) in enumerate(gen3.RUTAS.items()):
        xs, ys = zip(*pts)
        ax.plot(ys, xs, color=NARANJA, lw=2.2, solid_capstyle='round',
                label='Cruce de un operario' if i == 0 else None)
        ax.plot(ys, xs, 'o', color=NARANJA, ms=3)

    with open(os.path.join(ROOT, 'config', 'semantic_map.yaml')) as f:
        lugares = yaml.safe_load(f)['locations']
    for nombre, p in lugares.items():
        ax.plot(p['y'], p['x'], 'o', color=AZUL, ms=6, zorder=5)
        off = {'pasillo_izquierdo': (-4, -12), 'pasillo_oeste': (4, -11)}.get(nombre, (4, 4))
        ax.annotate(nombre, (p['y'], p['x']), xytext=off, textcoords='offset points',
                    fontsize=8, color=AZUL, weight='bold')
    ax.plot([], [], 'o', color=AZUL, label='Lugar del mapa semántico')
    ax.set_xlabel('y (m)')
    ax.set_ylabel('x (m)')
    ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.13), ncol=2, fontsize=8, frameon=False)
    fig.savefig(os.path.join(OUT, 'mapa_escenario3.pdf'))
    plt.close(fig)


def resultados_lenguaje():
    metodos = ['Solo reglas', 'Solo LLM', 'LLM + reglas']
    total = [89.3, 91.1, 98.2]
    parafrasis = [0, 100, 100]
    x = np.arange(len(metodos))
    fig, ax = plt.subplots(figsize=(5.2, 2.6))
    b1 = ax.bar(x - 0.18, total, 0.36, color=AZUL, label='56 órdenes')
    b2 = ax.bar(x + 0.18, parafrasis, 0.36, color=NARANJA, label='6 paráfrasis')
    for b in list(b1) + list(b2):
        ax.text(b.get_x() + b.get_width() / 2, b.get_height() + 1.5, f'{b.get_height():g}',
                ha='center', fontsize=8)
    ax.set_xticks(x, metodos)
    ax.set_ylabel('Acierto (%)')
    ax.set_ylim(0, 110)
    ax.legend(loc='upper center', bbox_to_anchor=(0.5, 1.16), fontsize=8, frameon=False, ncol=2)
    fig.savefig(os.path.join(OUT, 'resultados_lenguaje.pdf'))
    plt.close(fig)


def _leer(nombre):
    with open(os.path.join(RES, nombre)) as f:
        return list(csv.DictReader(f))


def resultados_tramos():
    """Tiempo por tramo y reacciones ante personas, experimento de 3 repeticiones."""
    rows = _leer('experimento_20261213_123510.csv')
    tramos = ['Tramo 1', 'Tramo 2', 'Tramo 3', 'Tramo 4']
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(7.4, 2.9))
    x = np.arange(4)
    for k, (cond, col, et) in enumerate([('con_deteccion', AZUL, 'Con detección'),
                                         ('solo_lidar', GRIS, 'Solo LiDAR')]):
        medias, desv = [], []
        for t in range(1, 5):
            v = [float(r['tiempo_s']) for r in rows
                 if r['condicion'] == cond and int(r['tramo']) == t]
            medias.append(st.mean(v))
            desv.append(st.stdev(v) if len(v) > 1 else 0)
        a1.bar(x + (k - 0.5) * 0.38, medias, 0.38, yerr=desv, capsize=2, color=col, label=et)
    a1.set_xticks(x, tramos, fontsize=8)
    a1.set_ylabel('Tiempo del tramo (s)')
    a1.legend(fontsize=8, frameon=False, loc='upper left', ncol=2)
    a1.set_ylim(0, 160)

    par = [sum(int(r['paradas_persona']) for r in rows
               if r['condicion'] == 'con_deteccion' and int(r['tramo']) == t) for t in range(1, 5)]
    fre = [sum(int(r['frenadas_persona']) for r in rows
               if r['condicion'] == 'con_deteccion' and int(r['tramo']) == t) for t in range(1, 5)]
    a2.bar(x - 0.19, fre, 0.38, color=NARANJA, label='Frenadas (PeopleSlowdown)')
    a2.bar(x + 0.19, par, 0.38, color='#b33a3a', label='Paradas (PeopleStop)')
    for i in range(4):
        a2.text(x[i] - 0.19, fre[i] + 0.4, str(fre[i]), ha='center', fontsize=7)
        a2.text(x[i] + 0.19, par[i] + 0.4, str(par[i]), ha='center', fontsize=7)
    a2.set_xticks(x, tramos, fontsize=8)
    a2.set_ylabel('Activaciones (3 repeticiones)')
    a2.legend(fontsize=7, frameon=False, loc='upper right')
    a2.set_ylim(0, max(fre) * 1.35)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, 'resultados_tramos.pdf'))
    plt.close(fig)


if __name__ == '__main__':
    os.makedirs(OUT, exist_ok=True)
    mapa_escenario()
    resultados_lenguaje()
    resultados_tramos()
    print('Figuras en', OUT)
