"""Utilidades de visión sin dependencias de ROS (solo numpy).

Convenciones:
  * Frame óptico de cámara: X derecha, Y abajo, Z hacia delante.
  * K = [fx 0 cx; 0 fy cy; 0 0 1] (CameraInfo.k).
"""
import math

import numpy as np

_ENCODINGS = {
    'rgb8': (np.uint8, 3), 'bgr8': (np.uint8, 3),
    'rgba8': (np.uint8, 4), 'bgra8': (np.uint8, 4),
    'mono8': (np.uint8, 1),
    '32FC1': (np.float32, 1), '16UC1': (np.uint16, 1),
}


def image_to_numpy(msg):
    """sensor_msgs/Image -> np.ndarray (sin cv_bridge)."""
    if msg.encoding not in _ENCODINGS:
        raise ValueError(f'Codificación no soportada: {msg.encoding}')
    dtype, ch = _ENCODINGS[msg.encoding]
    itemsize = np.dtype(dtype).itemsize
    arr = np.frombuffer(bytes(msg.data), dtype=dtype)
    row = msg.step // itemsize
    arr = arr.reshape(msg.height, row)[:, :msg.width * ch]
    if msg.is_bigendian != (np.little_endian is False) and itemsize > 1:
        arr = arr.byteswap()
    return arr.reshape(msg.height, msg.width, ch) if ch > 1 else arr.reshape(msg.height, msg.width)


def to_bgr(img, encoding):
    if encoding == 'rgb8':
        return img[:, :, ::-1].copy()
    if encoding == 'rgba8':
        return img[:, :, 2::-1].copy()
    if encoding == 'bgra8':
        return img[:, :, :3].copy()
    if encoding == 'mono8':
        return np.repeat(img[:, :, None], 3, axis=2)
    return img


def depth_to_meters(depth, encoding):
    if encoding == '16UC1':
        return depth.astype(np.float32) / 1000.0
    return depth.astype(np.float32)


def person_depth(depth_m, box, min_range=0.3, max_range=8.0):
    """Profundidad robusta de una persona dentro de su bounding box.

    Usa la mediana de la zona central del box (torso), para no mezclar el
    fondo que se ve por los lados. Devuelve (profundidad, (u, v)) o (None, None).
    """
    h, w = depth_m.shape
    x1, y1, x2, y2 = box
    bw, bh = x2 - x1, y2 - y1
    u1 = int(max(0, x1 + 0.30 * bw))
    u2 = int(min(w, x2 - 0.30 * bw))
    v1 = int(max(0, y1 + 0.25 * bh))
    v2 = int(min(h, y1 + 0.65 * bh))
    if u2 <= u1 or v2 <= v1:
        return None, None
    roi = depth_m[v1:v2, u1:u2]
    vals = roi[np.isfinite(roi) & (roi > min_range) & (roi < max_range)]
    if vals.size < 5:
        return None, None
    # Percentil 30: favorece la superficie más cercana (la persona) frente
    # a píxeles de fondo que se cuelan en el box
    return float(np.percentile(vals, 30)), ((u1 + u2) / 2.0, (v1 + v2) / 2.0)


def backproject(u, v, z, K):
    fx, cx, fy, cy = K[0], K[2], K[4], K[5]
    return np.array([(u - cx) * z / fx, (v - cy) * z / fy, z], dtype=np.float64)


def half_fov(K, width):
    fx, cx = K[0], K[2]
    return math.atan2(max(cx, width - cx), fx)


def _disc(pts, c, radius, ring_step):
    cx_, cz_ = float(c[0]), float(c[2])
    r = 0.0
    while r <= radius + 1e-9:
        n = max(1, int(2 * math.pi * r / ring_step))
        for k in range(n):
            a = 2 * math.pi * k / n
            pts.append((cx_ + r * math.cos(a), 0.0, cz_ + r * math.sin(a)))
        r += ring_step


def people_cloud_points(centers, radius, clear_range, hfov, ring_step=0.08,
                        fan_step_deg=1.0, predicted=(), pred_radius=0.30):
    """Nube (N,3) en frame óptico para la capa de personas.

    centers: lista de puntos (X, Y, Z) ópticos del centro de cada persona.
    Cada persona -> disco relleno de radio `radius` en el plano horizontal
    de la cámara (Y = 0). `predicted`: centros de las posiciones futuras de
    las personas que se mueven, con discos de `pred_radius`. Más un abanico
    a `clear_range` que solo limpia.
    """
    pts = []
    for c in centers:
        _disc(pts, c, radius, ring_step)
    for c in predicted:
        _disc(pts, c, pred_radius, ring_step)
    a = -hfov
    step = math.radians(fan_step_deg)
    while a <= hfov + 1e-9:
        pts.append((clear_range * math.sin(a), 0.0, clear_range * math.cos(a)))
        a += step
    return np.asarray(pts, dtype=np.float32).reshape(-1, 3)


def far_clear_points(radius, step_deg=0.15):
    """Anillo de 360º de puntos a `radius` m en el plano horizontal de la cámara.

    Solo sirve para limpiar la capa de personas del costmap global a partir de
    6 m (raytrace_min_range en config/people_layer.yaml): allí la cámara ya no
    marca a nadie, así que cualquier marca es de una persona que ya se fue.
    Con 0.15º entre rayos, a 15 m quedan a 3.9 cm, menos que una celda de 5 cm,
    y no quedan restos entre rayo y rayo.
    """
    n = int(round(360.0 / step_deg))
    a = np.radians(np.arange(n) * step_deg)
    pts = np.zeros((n, 3), dtype=np.float32)
    pts[:, 0] = radius * np.sin(a)
    pts[:, 2] = radius * np.cos(a)
    return pts


def quat_to_matrix(x, y, z, w):
    n = x * x + y * y + z * z + w * w
    s = 2.0 / n if n > 0 else 0.0
    return np.array([
        [1 - s * (y * y + z * z), s * (x * y - z * w), s * (x * z + y * w)],
        [s * (x * y + z * w), 1 - s * (x * x + z * z), s * (y * z - x * w)],
        [s * (x * z - y * w), s * (y * z + x * w), 1 - s * (x * x + y * y)],
    ])


def transform_point(p, translation, rotation_xyzw):
    R = quat_to_matrix(*rotation_xyzw)
    return R @ np.asarray(p, dtype=np.float64) + np.asarray(translation, dtype=np.float64)


def inverse_transform_point(p, translation, rotation_xyzw):
    """Inversa de transform_point: del frame destino al de origen."""
    R = quat_to_matrix(*rotation_xyzw)
    return R.T @ (np.asarray(p, dtype=np.float64) - np.asarray(translation, dtype=np.float64))
