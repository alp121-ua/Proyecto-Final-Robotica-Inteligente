"""Parser de órdenes en lenguaje natural (español) -> intención + destinos.

No depende de ROS: se puede probar con pytest o con `nli_eval`.

Estrategia (por orden):
  1. Normaliza el texto (minúsculas, sin tildes ni signos).
  2. Detecta la intención: cancelar, listar lugares, estado o navegar.
  3. Busca alias exactos de los lugares (el más largo primero, sin solapes)
     y los ordena por su posición en la frase -> permite varios destinos
     ("ve a la zona de carga y luego vuelve a la base").
  4. Si no hay coincidencia exacta, prueba coincidencia aproximada
     (difflib) sobre ventanas de 1 a 4 palabras, para tolerar erratas.
  5. Detecta modificadores: evitar peatones.

Este parser es el respaldo del LLM (utils/llm.py): se usa si el LLM no está,
tarda demasiado o devuelve algo inválido. "Parar" lo resuelve siempre este
parser, al instante, sin esperar al LLM.
"""
import difflib
import re
import unicodedata
from dataclasses import dataclass, field

NAVIGATE = 'navegar'
CANCEL = 'cancelar'
LIST = 'listar'
STATUS = 'estado'
UNKNOWN = 'desconocido'

_CANCEL_WORDS = {
    'para', 'parate', 'detente', 'detenete', 'cancela', 'cancelar', 'stop',
    'alto', 'frena', 'quieto', 'abortar', 'aborta',
}
_CANCEL_PHRASES = ('no te muevas', 'deja de moverte', 'para ya', 'no vayas', 'no sigas',
                   'olvidalo', 'dejalo')
_LIST_PHRASES = (
    'que lugares', 'donde puedes ir', 'a donde puedes ir', 'lista de lugares',
    'lugares disponibles', 'que sitios', 'destinos disponibles', 'ayuda',
    'que puedes hacer', 'que sabes hacer',
)
_LIST_WORDS = {'lugares', 'destinos', 'sitios', 'comandos', 'ordenes'}
_STATUS_PHRASES = ('donde estas', 'que haces', 'estado', 'como vas')
_RETURN_WORDS = {'vuelve', 'volver', 'regresa', 'regresar', 'retorna'}
# Acoplarse a la base para cargar. Ojo: "zona de carga" es un lugar, por eso
# no basta con la palabra "carga".
_DOCK_WORDS = {'cargate', 'recargate', 'acoplate', 'enchufate', 'conectate', 'atracate',
               'recargar', 'recarga'}
_DOCK_STEMS = ('recarg', 'cargate', 'cargarte', 'acoplat', 'acoplar', 'enchufat')
_DOCK_PHRASES = ('a cargar', 'ponte a cargar', 'cargar la bateria', 'cargar bateria',
                 'bateria baja', 'sin bateria', 'poca bateria', 'a la base de carga',
                 'estacion de carga', 'a cargarte')
_AVOID_VERBS = ('evitando', 'evita', 'esquivando', 'esquiva', 'sin chocar',
                'sin atropellar', 'con cuidado', 'rodeando', 'apartandote')
_PEOPLE_WORDS = ('peaton', 'peatones', 'gente', 'persona', 'personas',
                 'humanos', 'trabajadores', 'operarios')
# Palabras que no aportan al nombre del lugar (para la búsqueda aproximada)
_STOPWORDS = {
    've', 'ir', 'vete', 'vaya', 'anda', 'navega', 'dirigete', 'muevete',
    'llevame', 'lleva', 'acercate', 'a', 'al', 'la', 'el', 'los', 'las', 'de',
    'del', 'hasta', 'hacia', 'por', 'favor', 'y', 'luego', 'despues', 'tambien',
    'en', 'un', 'una', 'que', 'me', 'te', 'se', 'robot', 'porfa', 'porfavor',
    'quiero', 'puedes', 'podrias', 'necesito', 'tienes', 'tu', 'mi', 'con',
}

FUZZY_THRESHOLD = 0.82
FUZZY_CONFIDENT = 0.88
AMBIGUITY_MARGIN = 0.03


@dataclass
class ParseResult:
    intent: str
    destinations: list = field(default_factory=list)
    avoid_people: bool = False
    dock: bool = False              # al final, acoplarse a la base para cargar
    confident: bool = False         # destinos sacados de alias exactos / palabras clave
    explicit: bool = False          # algún lugar nombrado por un alias exacto
    ambiguous: list = field(default_factory=list)  # candidatos si hay duda
    method: str = 'reglas'
    normalized: str = ''

    def to_dict(self):
        return {
            'intent': self.intent,
            'destinations': self.destinations,
            'avoid_people': self.avoid_people,
            'dock': self.dock,
            'ambiguous': self.ambiguous,
            'method': self.method,
        }


def normalize(text):
    text = unicodedata.normalize('NFKD', text.lower())
    text = ''.join(c for c in text if not unicodedata.combining(c))
    text = re.sub(r'[^a-z0-9ñ ]+', ' ', text.replace('_', ' '))
    return re.sub(r'\s+', ' ', text).strip()


class CommandParser:
    def __init__(self, locations, default_return='inicio'):
        """locations: dict nombre -> objeto con atributo `aliases` (o lista)."""
        self.locations = locations
        self.default_return = default_return if default_return in locations else None
        self.alias_index = []  # (alias_normalizado, nombre_lugar)
        for name, loc in locations.items():
            aliases = getattr(loc, 'aliases', loc if isinstance(loc, list) else [])
            for alias in {normalize(name), *[normalize(a) for a in aliases]}:
                if alias:
                    self.alias_index.append((alias, name))
        # Más largos primero para que "pasillo izquierdo de abajo" gane a
        # "pasillo izquierdo".
        self.alias_index.sort(key=lambda t: len(t[0]), reverse=True)

    # ------------------------------------------------------------------ API
    def parse(self, text):
        norm = normalize(text)
        words = norm.split()
        res = ParseResult(intent=UNKNOWN, normalized=norm)
        if not norm:
            return res

        res.avoid_people = (any(v in norm for v in _AVOID_VERBS)
                            and any(p in words for p in _PEOPLE_WORDS))

        if self._is_cancel(norm, words):
            res.intent = CANCEL
            res.confident = True
            return res
        if any(p in norm for p in _LIST_PHRASES) or (
                _LIST_WORDS & set(words) and len(words) <= 4):
            res.intent = LIST
            res.confident = True
            return res

        found = self._exact_matches(norm)
        dests = _dedup_consecutive([n for _, n in found])
        res.confident = res.explicit = bool(found)
        if not dests:
            ambiguous = self._generic_reference(words)
            if not ambiguous:
                dests, ambiguous, score = self._fuzzy_matches(words)
                # errata clara ("pasilo centrall"): tan fiable como un alias exacto
                res.confident = res.explicit = bool(dests) and score >= FUZZY_CONFIDENT
            if ambiguous:
                res.ambiguous = ambiguous
                res.confident = True
                return res
            if dests:
                res.method = 'reglas-aproximado'

        # "vuelve"/"regresa" sin destino detrás -> volver al inicio
        # ("ve a la zona de carga y vuelve" -> [zona_carga, inicio])
        if self.default_return and _RETURN_WORDS & set(words):
            ret_pos = max(f' {norm} '.rfind(f' {w} ') for w in _RETURN_WORDS)
            last_pos = found[-1][0] if found else -1
            if not dests or (found and ret_pos > last_pos):
                if not dests:
                    res.confident = True    # "vuelve" a secas
                dests = _dedup_consecutive(dests + [self.default_return])

        res.dock = (bool(_DOCK_WORDS & set(words)) or any(p in norm for p in _DOCK_PHRASES)
                    or any(w.startswith(_DOCK_STEMS) for w in words))
        if res.dock and not dests:
            res.confident = True            # "cárgate" a secas -> volver a la base
        if res.dock and self.default_return:
            # para acoplarse hay que acabar delante de la base
            if not dests or dests[-1] != self.default_return:
                dests = dests + [self.default_return]

        if dests:
            res.intent = NAVIGATE
            res.destinations = dests
        elif any(p in norm for p in _STATUS_PHRASES):
            res.intent = STATUS
            res.confident = True
        return res

    # ------------------------------------------------------------ internos
    @staticmethod
    def _is_cancel(norm, words):
        if any(p in norm for p in _CANCEL_PHRASES):
            return True
        # "para" es también preposición ("para ir a..."): solo cuenta como
        # orden de parada si la frase es corta o empieza por ella.
        hits = _CANCEL_WORDS & set(words)
        if not hits:
            return False
        if hits == {'para'}:
            return words[0] == 'para' and len(words) <= 3
        return True

    def _exact_matches(self, norm):
        padded = f' {norm} '
        taken = []   # intervalos ocupados
        found = []   # (posición, lugar)
        for alias, name in self.alias_index:
            start = 0
            needle = f' {alias} '
            while True:
                i = padded.find(needle, start)
                if i < 0:
                    break
                span = (i, i + len(needle))
                if not any(a < span[1] and span[0] < b for a, b in taken):
                    taken.append(span)
                    found.append((i, name))
                start = i + 1
        found.sort()
        return found

    def _generic_reference(self, words):
        """'ve al pasillo' / 've a la zona': nombre genérico que encaja con varios lugares."""
        content = [w for w in words if w not in _STOPWORDS and w not in _RETURN_WORDS]
        if not content or len(content) > 2:
            return []
        phrase = ' '.join(content)
        cands = sorted({name for alias, name in self.alias_index
                        if alias == phrase or alias.startswith(phrase + ' ')})
        return cands if len(cands) >= 2 else []

    def _fuzzy_matches(self, words):
        content = [w for w in words if w not in _STOPWORDS]
        if not content:
            return [], [], 0.0
        best = {}  # lugar -> mejor puntuación
        for n in range(1, 5):
            for i in range(len(content) - n + 1):
                window = ' '.join(content[i:i + n])
                for alias, name in self.alias_index:
                    alias_c = ' '.join(w for w in alias.split() if w not in _STOPWORDS)
                    if not alias_c:
                        continue
                    score = difflib.SequenceMatcher(None, window, alias_c).ratio()
                    if score > best.get(name, 0.0):
                        best[name] = score
        ranked = sorted(best.items(), key=lambda t: t[1], reverse=True)
        if not ranked or ranked[0][1] < FUZZY_THRESHOLD:
            return [], [], 0.0
        if len(ranked) > 1 and ranked[0][1] - ranked[1][1] < AMBIGUITY_MARGIN:
            return [], [n for n, s in ranked if ranked[0][1] - s < AMBIGUITY_MARGIN], 0.0
        return [ranked[0][0]], [], ranked[0][1]


def _dedup_consecutive(seq):
    out = []
    for s in seq:
        if not out or out[-1] != s:
            out.append(s)
    return out
