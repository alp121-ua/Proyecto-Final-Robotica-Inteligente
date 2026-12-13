"""Consultas a Gazebo (gz sim) desde Python con la herramienta de línea `gz`.

Se usa en el experimento para leer la posición real del robot (la verdad del
simulador, no la estimación de AMCL) y para recolocarlo si se atasca.
"""
import math
import re
import subprocess

_TRIPLE = re.compile(r'\[(\S+) (\S+) (\S+)\]')


def run_gz(args, timeout=15.0):
    """Ejecuta `gz <args>` y devuelve la salida estándar ('' si falla)."""
    try:
        out = subprocess.run(['gz', *args], capture_output=True, text=True,
                             timeout=timeout)
        return out.stdout
    except (OSError, subprocess.TimeoutExpired):
        return ''


def parse_world_name(text):
    """Nombre del mundo en la respuesta de /gazebo/worlds (data: "...")."""
    m = re.search(r'data:\s*"([^"]+)"', text)
    return m.group(1) if m else None


def parse_model_pose(text):
    """(x, y, z, yaw) de la salida de `gz model -m <nombre> -p`, o None.

    Formato:  - Pose [ XYZ (m) ] [ RPY (rad) ]:
                [x y z]
                [roll pitch yaw]
    """
    triples = []
    for m in _TRIPLE.finditer(text):
        try:
            triples.append(tuple(float(v) for v in m.groups()))
        except ValueError:
            continue
    if len(triples) < 2:
        return None
    (x, y, z), (_, _, yaw) = triples[0], triples[1]
    if not all(math.isfinite(v) for v in (x, y, z, yaw)):
        return None
    return x, y, z, yaw


def world_name():
    return parse_world_name(run_gz(['service', '-s', '/gazebo/worlds',
                                    '--reqtype', 'gz.msgs.Empty',
                                    '--reptype', 'gz.msgs.StringMsg_V',
                                    '--timeout', '5000', '--req', '']))


def model_pose(model):
    return parse_model_pose(run_gz(['model', '-m', model, '-p']))


def set_model_pose(world, model, x, y, yaw, z=0.0):
    """Mueve el modelo a (x, y, yaw). Devuelve True si Gazebo lo confirma."""
    req = (f'name: "{model}", position: {{x: {x:.3f}, y: {y:.3f}, z: {z:.3f}}}, '
           f'orientation: {{z: {math.sin(yaw / 2):.6f}, w: {math.cos(yaw / 2):.6f}}}')
    out = run_gz(['service', '-s', f'/world/{world}/set_pose',
                  '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                  '--timeout', '5000', '--req', req])
    return 'true' in out
