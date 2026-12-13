"""Seguimiento de personas entre imágenes y predicción de su movimiento (sin ROS).

Cada detección (x, y en el mapa) se asocia con la pista más cercana dentro de
`gate` metros. La velocidad se estima con la diferencia de posiciones entre
imágenes, suavizada (media exponencial). Con esa velocidad se predice dónde
estará cada persona en los próximos segundos, para que el robot frene o se
aparte antes de que la persona llegue a su camino.
"""
import math
from dataclasses import dataclass, field
from itertools import count


@dataclass
class Track:
    id: int
    x: float
    y: float
    t: float
    vx: float = 0.0
    vy: float = 0.0
    hits: int = 1
    history: list = field(default_factory=list)

    @property
    def speed(self):
        return math.hypot(self.vx, self.vy)


class PeopleTracker:
    def __init__(self, gate=1.0, alpha=0.5, max_speed=2.0, max_age=1.0):
        self.gate = gate              # m máximos entre detección y pista
        self.alpha = alpha            # peso de la medida nueva en la velocidad
        self.max_speed = max_speed    # m/s, descarta saltos imposibles
        self.max_age = max_age        # s sin verla para olvidar la pista
        self.tracks = []
        self._ids = count(1)

    def update(self, detections, t):
        """detections: lista de (x, y) en el mapa en el instante t (s)."""
        self.tracks = [tr for tr in self.tracks if t - tr.t <= self.max_age]
        free = list(range(len(self.tracks)))
        pairs = sorted(
            (math.dist((tr.x, tr.y), d), i, j)
            for i, tr in enumerate(self.tracks) for j, d in enumerate(detections))
        used_det = set()
        for dist, i, j in pairs:
            if dist > self.gate or i not in free or j in used_det:
                continue
            tr = self.tracks[i]
            dt = t - tr.t
            x, y = detections[j]
            if dt > 1e-3:
                vx, vy = (x - tr.x) / dt, (y - tr.y) / dt
                sp = math.hypot(vx, vy)
                if sp > self.max_speed:
                    vx, vy = vx * self.max_speed / sp, vy * self.max_speed / sp
                a = self.alpha if tr.hits > 1 else 1.0
                tr.vx = a * vx + (1 - a) * tr.vx
                tr.vy = a * vy + (1 - a) * tr.vy
            tr.x, tr.y, tr.t = x, y, t
            tr.hits += 1
            free.remove(i)
            used_det.add(j)
        for j, (x, y) in enumerate(detections):
            if j not in used_det:
                self.tracks.append(Track(next(self._ids), x, y, t))
        return [tr for tr in self.tracks if tr.t == t]

    @staticmethod
    def predict(track, horizon=1.5, step=0.5, min_speed=0.15, min_hits=3):
        """Posiciones futuras [(x, y), ...] si la persona se mueve de forma fiable."""
        if track.hits < min_hits or track.speed < min_speed:
            return []
        n = int(round(horizon / step))
        return [(track.x + track.vx * step * k, track.y + track.vy * step * k)
                for k in range(1, n + 1)]
