import math

import numpy as np

from robotica_inteligente.utils.tracking import PeopleTracker
from robotica_inteligente.utils.vision import inverse_transform_point, transform_point


def test_velocity_and_prediction_of_walking_person():
    tr = PeopleTracker()
    # persona cruzando hacia +x a 0.5 m/s, vista a 7 Hz
    for k in range(10):
        t = k / 7.0
        tracks = tr.update([(1.0 + 0.5 * t, 2.0)], t)
    assert len(tracks) == 1 and tracks[0].id == 1
    assert math.isclose(tracks[0].vx, 0.5, abs_tol=0.02) and abs(tracks[0].vy) < 0.02
    fut = PeopleTracker.predict(tracks[0], horizon=1.5, step=0.5)
    x_now = tracks[0].x
    assert len(fut) == 3
    assert np.allclose([f[0] - x_now for f in fut], [0.25, 0.5, 0.75], atol=0.02)


def test_still_person_has_no_prediction_and_two_people_keep_ids():
    tr = PeopleTracker()
    for k in range(5):
        t = k * 0.15
        tracks = tr.update([(0.0, 0.0), (3.0, 0.0 + 0.4 * t)], t)
    ids = {round(tk.x): tk.id for tk in tracks}
    assert ids == {0: 1, 3: 2}
    still = next(tk for tk in tracks if tk.id == 1)
    assert PeopleTracker.predict(still) == []


def test_old_tracks_forgotten():
    tr = PeopleTracker(max_age=1.0)
    tr.update([(0.0, 0.0)], 0.0)
    tracks = tr.update([(0.2, 0.0)], 2.0)
    assert tracks[0].id == 2          # la pista 1 caducó


def test_inverse_transform_roundtrip():
    q = (0.1, -0.2, 0.3, 0.927)
    q = tuple(np.array(q) / np.linalg.norm(q))
    p = np.array([1.0, -2.0, 0.5])
    back = inverse_transform_point(transform_point(p, (3, 4, 0.3), q), (3, 4, 0.3), q)
    assert np.allclose(back, p)
