"""Carga del mapa semántico (config/semantic_map.yaml).

Formato:

    frame_id: map
    locations:
      pasillo_central:
        x: 1.75
        y: -19.75
        yaw: -1.57
        aliases: [pasillo principal, pasillo de abajo]

`aliases` es opcional. El nombre del lugar (con '_' cambiado por espacios)
cuenta siempre como alias.
"""
import math
import os
from dataclasses import dataclass, field

import yaml


@dataclass
class Location:
    name: str
    x: float
    y: float
    yaw: float = 0.0
    aliases: list = field(default_factory=list)
    description: str = ''


def default_semantic_map_path():
    """Ruta del YAML instalado en share/, o el del repo si no está instalado."""
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('robotica_inteligente'),
                            'config', 'semantic_map.yaml')
    except Exception:  # fuera de ROS (tests)
        here = os.path.dirname(os.path.abspath(__file__))
        return os.path.normpath(os.path.join(here, '..', '..', 'config',
                                             'semantic_map.yaml'))


def load_semantic_map(path=None):
    """Devuelve (frame_id, {nombre: Location})."""
    path = path or default_semantic_map_path()
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    frame = data.get('frame_id', 'map')
    locations = {}
    for name, loc in (data.get('locations') or {}).items():
        locations[name] = Location(
            name=name,
            x=float(loc['x']),
            y=float(loc['y']),
            yaw=float(loc.get('yaw', 0.0)),
            aliases=list(loc.get('aliases', []) or []),
            description=str(loc.get('descripcion', loc.get('description', ''))),
        )
    return frame, locations


def yaw_to_quaternion(yaw):
    """(z, w) del cuaternio para un giro yaw en el plano."""
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)
