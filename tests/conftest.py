import os
from pathlib import Path

import numpy as np
import pytest


class DummyTrackHandler:
    def __init__(self):
        self._s = np.linspace(0.0, 10.0, 5)
        self._zeros = np.zeros_like(self._s)
        self._ones = np.ones_like(self._s)

    def s_coord(self):
        return self._s

    def ref_line_x(self):
        return self._s

    def ref_line_y(self):
        return self._zeros

    def ref_line_z(self):
        return self._zeros

    def theta(self):
        return self._zeros

    def mu(self):
        return self._zeros

    def phi(self):
        return self._zeros

    def trackwidth_right(self):
        return self._ones

    def trackwidth_left(self):
        return self._ones

    def omega_x(self):
        return self._zeros

    def omega_y(self):
        return self._zeros

    def omega_z(self):
        return self._zeros

    def d_omega_x(self):
        return self._zeros

    def d_omega_y(self):
        return self._zeros

    def d_omega_z(self):
        return self._zeros

    def sn2cartesian(self, s, n):
        s = np.asarray(s)
        n = np.asarray(n)
        z = np.zeros_like(s)
        return np.column_stack([s, n, z])


@pytest.fixture()
def dummy_track_handler():
    return DummyTrackHandler()


@pytest.fixture()
def gggv_dir(tmp_path: Path):
    v_list = np.array([5.0, 10.0])
    g_list = np.array([1.0, 2.0])
    gg_exponent = np.array([[1.2, 1.2], [1.2, 1.2]])
    ax_min = np.array([[-2.0, -2.0], [-2.0, -2.0]])
    ax_max = np.array([[2.0, 2.0], [2.0, 2.0]])
    ay_max = np.array([[3.0, 3.0], [3.0, 3.0]])

    np.save(tmp_path / "v_list.npy", v_list)
    np.save(tmp_path / "g_list.npy", g_list)
    np.save(tmp_path / "gg_exponent.npy", gg_exponent)
    np.save(tmp_path / "ax_min.npy", ax_min)
    np.save(tmp_path / "ax_max.npy", ax_max)
    np.save(tmp_path / "ay_max.npy", ay_max)

    return tmp_path


@pytest.fixture()
def vehicle_params():
    return {
        "ax_max_scale": 1.0,
        "ax_min_scale": 1.0,
        "ay_scale": 1.0,
        "ax_machine_limits": [2.0] * 10,
        "gg_exponent_ax_pos": 1.2,
        "gg_exponent_ax_neg": 1.1,
    }
