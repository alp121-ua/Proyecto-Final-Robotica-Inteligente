import os

import yaml

from robotica_inteligente.nli_eval import evaluate
from robotica_inteligente.utils.nlu import CANCEL, NAVIGATE, CommandParser, normalize
from robotica_inteligente.utils.semantic_map import load_semantic_map

HERE = os.path.dirname(os.path.abspath(__file__))
MAP = os.path.join(HERE, '..', 'config', 'semantic_map.yaml')
CASES = os.path.join(HERE, '..', 'config', 'nli_eval.yaml')


def _parser():
    _, locs = load_semantic_map(MAP)
    return CommandParser(locs)


def test_normalize():
    assert normalize('¡Dirígete al PASILLO_central!') == 'dirigete al pasillo central'


def test_eval_set_passes():
    """Las reglas aciertan todo salvo las paráfrasis (eso es trabajo del LLM)."""
    with open(CASES) as f:
        cases = [c for c in yaml.safe_load(f)['casos'] if not c.get('parafrasis')]
    r = evaluate(_parser(), cases)
    assert r['acc_completa'] == 1.0, r['fallos']


def test_multi_destination_order():
    res = _parser().parse('ve a la zona norte, luego a la zona de carga y vuelve')
    assert res.intent == NAVIGATE
    assert res.destinations == ['zona_norte', 'zona_carga', 'inicio']


def test_cancel_has_priority():
    assert _parser().parse('para, no vayas a la zona de carga').intent == CANCEL


def test_semantic_locations_inside_map():
    """Todas las poses del semantic_map caen en celdas libres del mapa."""
    from PIL import Image  # noqa: E402  (solo para el test)
    import numpy as np
    maps = os.path.join(HERE, '..', 'maps')
    with open(os.path.join(maps, 'mapa_laboratorio.yaml')) as f:
        meta = yaml.safe_load(f)
    img = np.array(Image.open(os.path.join(maps, meta['image'])))
    res, (ox, oy, _) = meta['resolution'], meta['origin']
    _, locs = load_semantic_map(MAP)
    for name, loc in locs.items():
        row = int(img.shape[0] - (loc.y - oy) / res)
        col = int((loc.x - ox) / res)
        assert img[row, col] == 254, f'{name} no está en celda libre'
