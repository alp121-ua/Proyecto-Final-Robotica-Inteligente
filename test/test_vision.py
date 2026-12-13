import math

import numpy as np

from robotica_inteligente.utils.vision import (backproject, half_fov,
                                               people_cloud_points, person_depth,
                                               quat_to_matrix, transform_point)

# Intrínsecos de la OAK-D simulada del TB4: 320x240, hfov 1.25 rad
W, H, HFOV = 320, 240, 1.25
FX = (W / 2) / math.tan(HFOV / 2)
K = [FX, 0, W / 2, 0, FX, H / 2, 0, 0, 1]


def test_person_depth_ignores_background():
    depth = np.full((H, W), 9.0, np.float32)       # pared al fondo
    depth[60:200, 140:180] = 3.0                   # persona a 3 m
    depth[100:110, 150:160] = np.nan               # agujeros
    z, (u, v) = person_depth(depth, (130, 50, 190, 210))
    assert abs(z - 3.0) < 1e-6
    assert 140 <= u <= 180


def test_backproject_center_and_side():
    p = backproject(W / 2, H / 2, 2.0, K)
    assert np.allclose(p, [0, 0, 2.0])
    p = backproject(W, H / 2, 2.0, K)                # borde derecho
    assert math.isclose(math.atan2(p[0], p[2]), HFOV / 2, rel_tol=1e-6)


def test_cloud_disc_and_fan():
    pts = people_cloud_points([(0.0, 0.3, 3.0)], radius=0.4, clear_range=6.0,
                              hfov=half_fov(K, W))
    assert np.allclose(pts[:, 1], 0.0)             # todo en el plano horizontal
    d_person = np.hypot(pts[:, 0] - 0.0, pts[:, 2] - 3.0)
    rng = np.hypot(pts[:, 0], pts[:, 2])
    disc = d_person <= 0.4 + 1e-6
    fan = np.isclose(rng, 6.0)
    assert disc.sum() > 20 and fan.sum() > 60
    assert (disc | fan).all()
    # el disco queda dentro de obstacle_max_range (5.5) y el abanico fuera
    assert rng[disc].max() < 5.5 and rng[fan].min() > 5.5


def test_optical_to_body_rotation():
    # Rotación óptico -> cuerpo (x delante, y izquierda, z arriba):
    # RPY = (-pi/2, 0, -pi/2) como en el URDF de la OAK-D
    cr, sr = math.cos(-math.pi / 4), math.sin(-math.pi / 4)
    cy, sy = math.cos(-math.pi / 4), math.sin(-math.pi / 4)
    # q = qz(yaw) * qx(roll)
    qx = (sr * cy, sr * sy, cr * sy, cr * cy)
    R = quat_to_matrix(*qx)
    assert np.allclose(R @ [0, 0, 1], [1, 0, 0], atol=1e-9)   # Z óptico = delante
    assert np.allclose(R @ [1, 0, 0], [0, -1, 0], atol=1e-9)  # X óptico = derecha
    p = transform_point([0, 0, 2.0], [1.0, 2.0, 0.3], qx)
    assert np.allclose(p, [3.0, 2.0, 0.3], atol=1e-9)


def test_far_clear_points():
    from robotica_inteligente.utils.vision import far_clear_points
    pts = far_clear_points(15.0)
    assert pts.shape == (2400, 3)
    r = np.hypot(pts[:, 0], pts[:, 2])
    assert np.allclose(r, 15.0, atol=1e-3) and np.allclose(pts[:, 1], 0.0)
    # rayos contiguos a menos de una celda (5 cm) en el extremo
    assert 15.0 * np.radians(0.15) < 0.05
