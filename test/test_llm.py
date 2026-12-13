"""Prueba la integración con Ollama usando un servidor HTTP falso (sin GPU ni modelo)."""
import json
import os
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer

import pytest

from robotica_inteligente.utils.llm import LlmParser, interpret
from robotica_inteligente.utils.nlu import CANCEL, NAVIGATE, CommandParser
from robotica_inteligente.utils.semantic_map import load_semantic_map

HERE = os.path.dirname(os.path.abspath(__file__))
_, LOCS = load_semantic_map(os.path.join(HERE, '..', 'config', 'semantic_map.yaml'))

# respuesta del "modelo" según la última frase del usuario
RESPUESTAS = {
    'pasate por la estanteria del fondo y luego a la cafeteria':
        {'intent': 'navegar', 'destinations': ['zona_norte', 'zona_descanso'],
         'avoid_people': False, 'dock': False},
    've al despacho del jefe':
        {'intent': 'navegar', 'destinations': ['despacho'], 'avoid_people': False, 'dock': False},
    'necesito que recargues':
        {'intent': 'navegar', 'destinations': [], 'avoid_people': False, 'dock': True},
    've al pasillo central':
        {'intent': 'desconocido', 'destinations': [], 'avoid_people': False, 'dock': False},
}
RECIBIDO = {}


class FakeOllama(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, obj):
        data = json.dumps(obj).encode()
        self.send_response(200)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        self._send({'models': [{'name': 'qwen2.5:3b'}]})

    def do_POST(self):
        body = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
        RECIBIDO['last'] = body
        text = body['messages'][-1]['content']
        out = RESPUESTAS.get(text, {'intent': 'desconocido', 'destinations': [],
                                    'avoid_people': False, 'dock': False})
        self._send({'message': {'role': 'assistant', 'content': json.dumps(out)}})


@pytest.fixture(scope='module')
def server():
    srv = HTTPServer(('127.0.0.1', 0), FakeOllama)
    th = threading.Thread(target=srv.serve_forever, daemon=True)
    th.start()
    yield f'http://127.0.0.1:{srv.server_port}'
    srv.shutdown()


def test_llm_understands_and_schema_restricts_places(server):
    llm = LlmParser(LOCS, url=server)
    assert llm.server_up() and llm.has_model()
    res = llm.parse('pasate por la estanteria del fondo y luego a la cafeteria')
    assert res.method == 'llm' and res.destinations == ['zona_norte', 'zona_descanso']
    schema = RECIBIDO['last']['format']
    assert set(schema['properties']['destinations']['items']['enum']) == set(LOCS)


def test_invented_place_is_rejected(server):
    llm = LlmParser(LOCS, url=server)
    assert llm.parse('ve al despacho del jefe') is None


def test_dock_is_decided_by_rules(server):
    rules = CommandParser(LOCS)
    res = interpret('necesito que recargues', rules, LlmParser(LOCS, url=server))
    assert res.intent == NAVIGATE and res.destinations == ['inicio'] and res.dock


def test_paraphrase_goes_to_llm_and_ambiguous_to_rules(server):
    rules = CommandParser(LOCS)
    llm = LlmParser(LOCS, url=server)
    res = interpret('pasate por la estanteria del fondo y luego a la cafeteria', rules, llm)
    # las reglas reconocen "cafeteria" pero no "estanteria del fondo": no están seguras... salvo
    # que el alias exacto ya cubra la frase; en ambos casos el resultado debe ser el del LLM
    assert res.destinations == ['zona_norte', 'zona_descanso']
    RECIBIDO.clear()
    res = interpret('ve al pasillo', rules, llm)
    assert res.ambiguous and 'last' not in RECIBIDO


def test_interpret_fallbacks(server):
    rules = CommandParser(LOCS)
    llm = LlmParser(LOCS, url=server)
    # parar: siempre reglas, sin preguntar al LLM
    RECIBIDO.clear()
    assert interpret('para', rules, llm).intent == CANCEL and 'last' not in RECIBIDO
    # el LLM dice otra cosa pero hay un lugar exacto -> reglas
    res = interpret('ve al pasillo central', rules, llm)
    assert res.destinations == ['pasillo_central'] and res.method == 'reglas (corrigen al LLM)'
    # sin servidor -> reglas
    off = LlmParser(LOCS, url='http://127.0.0.1:9', timeout=0.5)
    res = interpret('ve a la zona de carga', rules, off)
    assert res.destinations == ['zona_carga'] and res.method.startswith('reglas')


def test_llm_cannot_add_places_to_keyword_only_orders(server):
    RESPUESTAS['tengo poca bateria'] = {'intent': 'navegar',
                                        'destinations': ['zona_carga', 'inicio'],
                                        'avoid_people': False}
    res = interpret('tengo poca bateria', CommandParser(LOCS), LlmParser(LOCS, url=server))
    assert res.destinations == ['inicio'] and res.dock
