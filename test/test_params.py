import os

import yaml

from robotica_inteligente.utils.params import build_nav2_params, sdf_world_name

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, '..')


def _fake_tb4_nav2(tmp_path):
    base = {
        'local_costmap': {'local_costmap': {'ros__parameters': {
            'plugins': ['static_layer', 'voxel_layer', 'inflation_layer'], 'width': 3}}},
        'global_costmap': {'global_costmap': {'ros__parameters': {
            'plugins': ['static_layer', 'obstacle_layer', 'inflation_layer'],
            'update_frequency': 1.0}}},
    }
    p = tmp_path / 'nav2.yaml'
    p.write_text(yaml.safe_dump(base))
    return str(p)


def test_people_layer_inserted_before_inflation(tmp_path):
    params = build_nav2_params(_fake_tb4_nav2(tmp_path),
                               os.path.join(ROOT, 'config', 'people_layer.yaml'))
    loc = params['local_costmap']['local_costmap']['ros__parameters']
    glo = params['global_costmap']['global_costmap']['ros__parameters']
    assert loc['plugins'] == ['static_layer', 'voxel_layer', 'people_layer', 'inflation_layer']
    assert glo['plugins'][-2:] == ['people_layer', 'inflation_layer']
    assert loc['people_layer']['people']['topic'] == '/people/cloud'
    assert loc['width'] == 5 and glo['update_frequency'] == 3.0


def test_without_people_layer(tmp_path):
    params = build_nav2_params(_fake_tb4_nav2(tmp_path),
                               os.path.join(ROOT, 'config', 'people_layer.yaml'),
                               with_people=False)
    loc = params['local_costmap']['local_costmap']['ros__parameters']
    assert 'people_layer' not in loc['plugins']


def test_world_names_match_files():
    for name in ('escenario1', 'escenario2'):
        assert sdf_world_name(os.path.join(ROOT, 'worlds', name + '.sdf')) == name


def test_dock_layer_inserted(tmp_path):
    params = build_nav2_params(_fake_tb4_nav2(tmp_path),
                               os.path.join(ROOT, 'config', 'people_layer.yaml'),
                               dock_layer_yaml=os.path.join(ROOT, 'config', 'dock_layer.yaml'))
    for cm in ('local_costmap', 'global_costmap'):
        p = params[cm][cm]['ros__parameters']
        assert p['plugins'][-3:] == ['dock_layer', 'people_layer', 'inflation_layer']
        assert p['dock_layer']['dock']['clearing'] is False


def test_dock_points_in_front_of_robot():
    import math
    import numpy as np
    from robotica_inteligente.utils.dock import dock_box_points
    pts = dock_box_points(0.0, 0.0, 0.0)
    assert np.isclose(pts[:, 0].mean(), 0.202, atol=1e-3) and np.isclose(pts[:, 1].mean(), 0.0)
    # robot girado 90º: la base queda en +y
    pts = dock_box_points(1.0, 2.0, math.pi / 2)
    assert np.isclose(pts[:, 0].mean(), 1.0, atol=1e-3)
    assert np.isclose(pts[:, 1].mean(), 2.202, atol=1e-3)


def test_summary_table():
    from robotica_inteligente.utils.metrics import summary_table
    base = {'paradas_persona': 0, 'esperas': 0, 'choques': 0,
            'vel_cerca_persona_m_s': '', 'muestras_cerca': 0}
    rows = [
        dict(base, condicion='con', resultado='conseguida', tiempo_s=40.0, longitud_m=20.0,
             dist_min_persona_m=1.2, paradas_persona=2, vel_cerca_persona_m_s=0.05,
             muestras_cerca=30),
        dict(base, condicion='con', resultado='abortada', tiempo_s=90.0, longitud_m=5.0,
             dist_min_persona_m=0.9, vel_cerca_persona_m_s=0.15, muestras_cerca=10,
             recolocado='robot'),
        dict(base, condicion='sin', resultado='conseguida', tiempo_s=30.0, longitud_m=19.0,
             dist_min_persona_m='', choques=1),
    ]
    t = summary_table(rows, ['con', 'sin'])
    assert '| con | 2 | 50 % | 0.075 (40 muestras) | 40.0 | 20.0 | 0.90 (media 1.05) | 2 | 0 | 0 | 1 |' in t
    assert '| sin | 1 | 100 % | - | 30.0 | 19.0 | - | 0 | 0 | 1 | 0 |' in t


def test_escenario3_world():
    assert sdf_world_name(os.path.join(ROOT, 'worlds', 'escenario3.sdf')) == 'escenario3'
