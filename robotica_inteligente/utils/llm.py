"""Intérprete de órdenes con un LLM local (Ollama), sin dependencias de ROS.

  * El modelo recibe los lugares del semantic_map (nombre, alias, descripción)
    y unos ejemplos, y debe contestar un JSON con intención, destinos y si hay
    que evitar personas. "Cargar" lo decide el parser de reglas: el modelo de
    3B lo confundía con "zona de carga", "base" o "vuelve".
  * La salida se restringe con un esquema JSON (structured outputs de Ollama):
    `destinations` solo puede contener nombres de lugares que existen, así el
    modelo no puede inventarse destinos.
  * Si Ollama no está, tarda más de `timeout` o la respuesta no valida, parse()
    devuelve None y el nodo usa el parser de reglas (utils/nlu.py).

Ollama se instala dentro del contenedor con scripts/instalar_dependencias.sh.
"""
import json
import os
import shutil
import subprocess
import time
import urllib.error
import urllib.request

from robotica_inteligente.utils.nlu import (CANCEL, LIST, NAVIGATE, STATUS,
                                            UNKNOWN, ParseResult, normalize)

INTENTS = [NAVIGATE, CANCEL, LIST, STATUS, UNKNOWN]

_SYSTEM = """Eres el intérprete de órdenes de un robot móvil (TurtleBot 4) que trabaja en un almacén.
Traduces lo que dice el operario a un JSON. No conversas: solo devuelves el JSON.

Lugares que existen. A la izquierda el NOMBRE que debes usar; a la derecha,
cómo puede llamarlo el operario y qué hay allí:
{places}

Campos del JSON:
- intent: "navegar" si debe ir a uno o más lugares; "cancelar" si debe parar o
  dejar lo que hace; "listar" si pregunta qué lugares conoce o qué sabe hacer;
  "estado" si pregunta dónde está o cómo va; "desconocido" en otro caso.
- destinations: NOMBRES de los lugares en el orden en que debe visitarlos.
  Vacío si no navega. "vuelve", "regresa", "a casa", "a la base" = "inicio".
- avoid_people: true SOLO si pide expresamente evitar, esquivar o tener
  cuidado con personas, peatones u operarios. Si no lo dice, false.

Si la orden no deja claro a qué lugar ir (p. ej. "el pasillo", y hay varios),
intent = "desconocido" y destinations vacío.
Si menciona un lugar que NO está en la lista (una oficina, un aseo...), NO lo
cambies por el más parecido: intent = "desconocido" y destinations vacío."""

_EXAMPLES = [
    ('llévame al pasillo principal sin atropellar a nadie',
     {'intent': NAVIGATE, 'destinations': ['pasillo_central'], 'avoid_people': True}),
    ('pásate por donde se toman el café y luego vuelve',
     {'intent': NAVIGATE, 'destinations': ['zona_descanso', 'inicio'], 'avoid_people': False}),
    ('quieto ahí', {'intent': CANCEL, 'destinations': [], 'avoid_people': False}),
    ('ve al pasillo', {'intent': UNKNOWN, 'destinations': [], 'avoid_people': False}),
    ('llévame al despacho del jefe', {'intent': UNKNOWN, 'destinations': [],
                                      'avoid_people': False}),
]


def _schema(place_names):
    return {
        'type': 'object',
        'properties': {
            'intent': {'type': 'string', 'enum': INTENTS},
            'destinations': {'type': 'array', 'items': {'type': 'string', 'enum': place_names}},
            'avoid_people': {'type': 'boolean'},
        },
        'required': ['intent', 'destinations', 'avoid_people'],
    }


class LlmParser:
    def __init__(self, locations, url='http://localhost:11434', model='qwen2.5:3b',
                 timeout=8.0, default_return='inicio'):
        self.locations = locations
        self.url = url.rstrip('/')
        self.model = model
        self.timeout = timeout
        self.default_return = default_return if default_return in locations else None
        self.server_proc = None
        lines = []
        for name, loc in locations.items():
            aliases = ' / '.join(getattr(loc, 'aliases', []) or [])
            desc = getattr(loc, 'description', '')
            lines.append(f'- {name}  <-  {aliases}' + (f'  ({desc})' if desc else ''))
        self.system = _SYSTEM.format(places='\n'.join(lines))
        # los ejemplos solo se usan si sus lugares existen en este mapa
        self.examples = [(t, o) for t, o in _EXAMPLES
                         if all(d in locations for d in o['destinations'])]

    # ------------------------------------------------------------ servidor
    def _get(self, path, timeout=2.0):
        with urllib.request.urlopen(self.url + path, timeout=timeout) as r:
            return json.loads(r.read().decode())

    def _post(self, path, body, timeout):
        req = urllib.request.Request(self.url + path, data=json.dumps(body).encode(),
                                     headers={'Content-Type': 'application/json'})
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.loads(r.read().decode())

    def server_up(self):
        try:
            self._get('/api/tags')
            return True
        except Exception:
            return False

    def ensure_server(self, autostart=True, wait=15.0, log_path=None):
        """Arranca `ollama serve` si no está corriendo. Devuelve (ok, mensaje)."""
        if self.server_up():
            return True, 'servidor Ollama ya en marcha'
        if not autostart:
            return False, f'Ollama no responde en {self.url}'
        exe = shutil.which('ollama')
        if exe is None:
            return False, ('Ollama no está instalado en el contenedor '
                           '(scripts/instalar_dependencias.sh)')
        log_path = log_path or os.path.expanduser('~/.ros/ollama.log')
        os.makedirs(os.path.dirname(log_path), exist_ok=True)
        log = open(log_path, 'a')
        self.server_proc = subprocess.Popen([exe, 'serve'], stdout=log, stderr=log,
                                            start_new_session=True)
        t0 = time.monotonic()
        while time.monotonic() - t0 < wait:
            if self.server_up():
                return True, f'servidor Ollama arrancado (log en {log_path})'
            time.sleep(0.5)
        return False, f'Ollama no arranca, mira {log_path}'

    def has_model(self):
        try:
            names = [m.get('name', '') for m in self._get('/api/tags').get('models', [])]
        except Exception:
            return False
        base = self.model if ':' in self.model else self.model + ':latest'
        return any(n == self.model or n == base for n in names)

    def warmup(self):
        """Carga el modelo en memoria (la primera llamada tarda varios segundos)."""
        try:
            self._post('/api/generate', {'model': self.model, 'prompt': 'hola',
                                         'stream': False, 'keep_alive': '60m',
                                         'options': {'num_predict': 1}}, timeout=120)
            return True
        except Exception:
            return False

    def stop_server(self):
        if self.server_proc is not None and self.server_proc.poll() is None:
            self.server_proc.terminate()

    # -------------------------------------------------------------- parse
    def parse(self, text):
        messages = [{'role': 'system', 'content': self.system}]
        for t, out in self.examples:
            messages.append({'role': 'user', 'content': t})
            messages.append({'role': 'assistant', 'content': json.dumps(out, ensure_ascii=False)})
        messages.append({'role': 'user', 'content': text})
        body = {
            'model': self.model, 'messages': messages, 'stream': False,
            'format': _schema(list(self.locations)), 'keep_alive': '60m',
            'options': {'temperature': 0, 'num_predict': 120},
        }
        try:
            raw = self._post('/api/chat', body, timeout=self.timeout)
            data = json.loads(raw['message']['content'])
        except (urllib.error.URLError, TimeoutError, OSError, KeyError, ValueError):
            return None
        return self.validate(data, text)

    def validate(self, data, text=''):
        if not isinstance(data, dict):
            return None
        intent = data.get('intent', UNKNOWN)
        if intent not in INTENTS:
            return None
        dests = [d for d in data.get('destinations', []) or [] if d in self.locations]
        if len(dests) != len(data.get('destinations', []) or []):
            return None                       # se ha inventado un lugar
        if intent == NAVIGATE and not dests:
            return None
        if intent != NAVIGATE:
            dests = []
        out = []
        for d in dests:                       # sin repetidos consecutivos
            if not out or out[-1] != d:
                out.append(d)
        return ParseResult(intent=intent, destinations=out,
                           avoid_people=bool(data.get('avoid_people', False)),
                           method='llm', normalized=normalize(text))


def _is_subsequence(short, long):
    it = iter(long)
    return all(x in it for x in short)


def interpret(text, rules, llm=None):
    """Orden -> ParseResult: el LLM interpreta y las reglas verifican.

    1. "Parar" y las referencias ambiguas ("ve al pasillo") las resuelven las
       reglas sin esperar al LLM.
    2. Si las reglas han encontrado destinos por alias exactos (confident):
       - el LLM incluye esos mismos destinos en el mismo orden (puede añadir
         otros descritos con otras palabras) -> se usa el LLM ("llm+reglas");
       - el LLM cambia o quita alguno -> ganan las reglas: un alias exacto es
         más fiable que un modelo de 3B.
    3. Si las reglas no están seguras (frases con otras palabras, erratas),
       manda el LLM: es donde aporta.
    4. Sin LLM, o si falla, reglas.
    "Cargar" (dock) siempre lo deciden las reglas.
    """
    by_rules = rules.parse(text)
    if by_rules.intent == CANCEL or by_rules.ambiguous or llm is None:
        return by_rules
    by_llm = llm.parse(text)
    if by_llm is None:
        by_rules.method = 'reglas (LLM sin respuesta)'
        return by_rules

    if by_rules.confident:
        same = by_llm.intent == by_rules.intent and by_llm.destinations == by_rules.destinations
        # solo si la orden nombra algún lugar: "tengo poca batería" o "vuelve"
        # a secas no admiten que el LLM añada destinos
        extends = (by_rules.explicit and by_llm.intent == by_rules.intent == NAVIGATE
                   and _is_subsequence(by_rules.destinations, by_llm.destinations))
        if same or extends:
            # el LLM respeta todo lo que las reglas reconocen por nombre exacto
            # (y puede añadir lugares descritos con otras palabras)
            by_llm.method = 'llm+reglas'
            by_llm.dock = by_rules.dock
            by_llm.avoid_people = by_llm.avoid_people or by_rules.avoid_people
            if by_llm.dock and by_llm.destinations[-1:] != [rules.default_return]:
                by_llm.destinations = by_llm.destinations + [rules.default_return]
            return by_llm
        by_rules.method = 'reglas (corrigen al LLM)'
        return by_rules

    if by_llm.intent == UNKNOWN and by_rules.intent != UNKNOWN:
        by_rules.method = 'reglas (LLM dudó)'
        return by_rules
    by_llm.dock = by_rules.dock
    if by_llm.dock and rules.default_return and (
            not by_llm.destinations or by_llm.destinations[-1] != rules.default_return):
        by_llm.destinations = by_llm.destinations + [rules.default_return]
        by_llm.intent = NAVIGATE
    by_llm.avoid_people = by_llm.avoid_people or by_rules.avoid_people
    return by_llm
