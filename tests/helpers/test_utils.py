import numpy as np

from frenet_optimization_velocity.helpers.utils import calc_time_vector


def test_calc_time_vector_linear(dummy_track_handler):
    s = np.array([0.0, 5.0, 10.0])
    n = np.zeros_like(s)
    v = np.array([5.0, 5.0, 5.0])

    raceline = {"s": s, "n": n, "V": v}

    t = calc_time_vector(track_handler=dummy_track_handler, raw_raceline=raceline)

    assert t.shape == s.shape
    assert np.isclose(t[0], 0.0)
    assert np.all(np.diff(t) > 0)
    assert np.isclose(t[-1], 2.0)
