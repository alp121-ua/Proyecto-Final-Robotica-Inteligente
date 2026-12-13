"""Generación de ficheros de parámetros en tiempo de lanzamiento.

En vez de copiar enteros los YAML del TurtleBot 4 (que cambian entre
versiones), se leen los instalados y se les aplican nuestros cambios:

  * nav2: se añaden la capa de la base de carga (config/dock_layer.yaml) y
    la de personas (config/people_layer.yaml) a los costmaps local y global,
    y los ajustes de `overrides`.
  * localization (AMCL): pose inicial fija para no tener que usar
    "2D Pose Estimate" en RViz.
  * RViz: se añaden displays para /people/markers y /people/debug_image.
"""
import copy
import os
import re
import tempfile

import yaml


def _out_dir():
    d = os.path.join(tempfile.gettempdir(), 'robotica_inteligente')
    os.makedirs(d, exist_ok=True)
    return d


def _write(name, data):
    path = os.path.join(_out_dir(), name)
    with open(path, 'w') as f:
        yaml.safe_dump(data, f, sort_keys=False, allow_unicode=True)
    return path


def _deep_update(dst, src):
    for k, v in src.items():
        if isinstance(v, dict) and isinstance(dst.get(k), dict):
            _deep_update(dst[k], v)
        else:
            dst[k] = copy.deepcopy(v)
    return dst


def _insert_layer(params, name, local_cfg, global_cfg):
    """Añade una capa a ambos costmaps, justo antes de la inflación."""
    for costmap, cfg in (('local_costmap', local_cfg), ('global_costmap', global_cfg)):
        p = params[costmap][costmap]['ros__parameters']
        p[name] = copy.deepcopy(cfg)
        plugins = list(p['plugins'])
        if name not in plugins:
            idx = plugins.index('inflation_layer') if 'inflation_layer' in plugins else len(plugins)
            plugins.insert(idx, name)
        p['plugins'] = plugins


def _add_people_to_collision_monitor(params, cm_cfg):
    """Fuente /people/cloud y zonas de frenado/parada en el collision_monitor."""
    cm = params.setdefault('collision_monitor', {}).setdefault('ros__parameters', {})
    sources = list(cm.get('observation_sources', ['scan']))
    if 'people' not in sources:
        sources.append('people')
    cm['observation_sources'] = sources
    cm['people'] = copy.deepcopy(cm_cfg['source'])
    polygons = list(cm.get('polygons', []))
    # El polígono "approach" del TB4 usa todas las fuentes por defecto: se le
    # deja solo el LiDAR para que las personas las gestionen nuestras zonas.
    for name in polygons:
        if isinstance(cm.get(name), dict) and 'sources_names' not in cm[name]:
            cm[name]['sources_names'] = [x for x in sources if x != 'people']
    for name, cfg in cm_cfg['polygons'].items():
        if name not in polygons:
            polygons.append(name)
        cm[name] = copy.deepcopy(cfg)
    cm['polygons'] = polygons


def build_nav2_params(base_nav2_yaml, people_layer_yaml, with_people=True,
                      dock_layer_yaml=None, bt_xml=None):
    """Devuelve el dict de parámetros Nav2 con nuestras capas añadidas."""
    with open(base_nav2_yaml) as f:
        params = yaml.safe_load(f)
    with open(people_layer_yaml) as f:
        people = yaml.safe_load(f)

    _deep_update(params, people.get('overrides', {}) or {})

    if dock_layer_yaml:
        with open(dock_layer_yaml) as f:
            dock = yaml.safe_load(f)
        _insert_layer(params, dock['layer_name'], dock['local_layer'], dock['global_layer'])
    if with_people:
        _insert_layer(params, people['layer_name'], people['local_layer'], people['global_layer'])
        if 'collision_monitor' in people:
            _add_people_to_collision_monitor(params, people['collision_monitor'])
    if bt_xml:
        bt = params.setdefault('bt_navigator', {}).setdefault('ros__parameters', {})
        bt['default_nav_to_pose_bt_xml'] = bt_xml
    return params


def write_nav2_params(base_nav2_yaml, people_layer_yaml, with_people=True,
                      dock_layer_yaml=None, bt_xml=None):
    return _write('nav2_params.yaml', build_nav2_params(
        base_nav2_yaml, people_layer_yaml, with_people, dock_layer_yaml, bt_xml))


def build_localization_params(base_yaml, x=0.0, y=0.0, yaw=0.0):
    with open(base_yaml) as f:
        params = yaml.safe_load(f)
    amcl = params.setdefault('amcl', {}).setdefault('ros__parameters', {})
    amcl['set_initial_pose'] = True
    amcl['initial_pose'] = {'x': float(x), 'y': float(y), 'z': 0.0, 'yaw': float(yaw)}
    return params


def write_localization_params(base_yaml, x=0.0, y=0.0, yaw=0.0):
    return _write('localization.yaml', build_localization_params(base_yaml, x, y, yaw))


def _topic(value):
    return {'Depth': 5, 'Durability Policy': 'Volatile', 'History Policy': 'Keep Last',
            'Reliability Policy': 'Reliable', 'Value': value}


def build_rviz_config(base_rviz):
    with open(base_rviz) as f:
        cfg = yaml.safe_load(f)
    displays = cfg['Visualization Manager']['Displays']
    displays.append({
        'Class': 'rviz_default_plugins/MarkerArray', 'Enabled': True,
        'Name': 'Personas detectadas', 'Namespaces': {},
        'Topic': _topic('/people/markers'), 'Value': True,
    })
    displays.append({
        'Class': 'rviz_default_plugins/MarkerArray', 'Enabled': True,
        'Name': 'Lugares', 'Namespaces': {}, 'Topic': _topic('/nli/lugares'), 'Value': True,
    })
    displays.append({
        'Class': 'rviz_default_plugins/MarkerArray', 'Enabled': True,
        'Name': 'Plan de la orden', 'Namespaces': {}, 'Topic': _topic('/nli/plan'),
        'Value': True,
    })
    for name, topic, color in (('Zona de parada (personas)', '/people_stop_zone', '255; 0; 0'),
                               ('Zona de frenado (personas)', '/people_slowdown_zone',
                                '255; 170; 0')):
        displays.append({
            'Class': 'rviz_default_plugins/Polygon', 'Enabled': True, 'Name': name,
            'Color': color, 'Alpha': 1.0, 'Topic': _topic(topic), 'Value': True,
        })
    displays.append({
        'Class': 'rviz_default_plugins/Image', 'Enabled': True,
        'Name': 'Camara YOLO', 'Normalize Range': True,
        'Topic': _topic('/people/debug_image'), 'Value': True,
    })
    return cfg


def write_rviz_config(base_rviz):
    path = os.path.join(_out_dir(), 'navigation_people.rviz')
    with open(path, 'w') as f:
        yaml.safe_dump(build_rviz_config(base_rviz), f, sort_keys=False)
    return path


def sdf_world_name(sdf_path):
    """Lee <world name='...'> del SDF (lo necesita el puente ros_gz)."""
    with open(sdf_path) as f:
        m = re.search(r"<world\s+name\s*=\s*['\"]([^'\"]+)['\"]", f.read())
    if not m:
        raise ValueError(f'No encuentro <world name=...> en {sdf_path}')
    return m.group(1)
