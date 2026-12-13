"""Resumen de los experimentos (sin ROS, para poder probarlo)."""
import statistics as st


def _mean(values, fmt='{:.1f}'):
    return fmt.format(st.mean(values)) if values else '-'


def summary_table(rows, conditions):
    """Tabla Markdown con una fila por condición."""
    lines = ['| Condición | Tramos | Éxito | Vel. con persona a < 1.5 m delante (m/s) | '
             'Tiempo medio (s) | Longitud media (m) | Dist. mín. a persona (m) | '
             'Paradas por persona | Esperas | Choques | Recolocaciones |',
             '|---|---|---|---|---|---|---|---|---|---|---|']
    for cond in conditions:
        r = [x for x in rows if x['condicion'] == cond]
        if not r:
            continue
        ok = [x for x in r if x['resultado'] == 'conseguida']
        dists = [x['dist_min_persona_m'] for x in r if x['dist_min_persona_m'] != '']
        dist_txt = f'{min(dists):.2f} (media {st.mean(dists):.2f})' if dists else '-'
        # media ponderada por el número de muestras de cada tramo
        n = sum(int(x.get('muestras_cerca') or 0) for x in r)
        vsum = sum(float(x['vel_cerca_persona_m_s']) * int(x['muestras_cerca'])
                   for x in r if x.get('vel_cerca_persona_m_s') not in ('', None))
        vel_txt = f'{vsum / n:.3f} ({n} muestras)' if n else '-'
        lines.append(
            f'| {cond} | {len(r)} | {100 * len(ok) / len(r):.0f} % | {vel_txt} | '
            f'{_mean([x["tiempo_s"] for x in ok])} | {_mean([x["longitud_m"] for x in ok])} | '
            f'{dist_txt} | {sum(x["paradas_persona"] for x in r)} | '
            f'{sum(x["esperas"] for x in r)} | {sum(x["choques"] for x in r)} | '
            f'{sum(1 for x in r if x.get("recolocado"))} |')
    return '\n'.join(lines)
