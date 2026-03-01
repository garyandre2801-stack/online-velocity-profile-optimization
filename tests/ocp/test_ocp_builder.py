import os
import pytest


def test_define_ocp_basic():
    acados = pytest.importorskip("acados_template")

    from frenet_optimization_velocity.ocp.ocp_builder import define_ocp

    class DummyModel:
        pass

    ocp = define_ocp(model=DummyModel())

    assert ocp.dims.nx == 2
    assert ocp.dims.nu == 1
    assert ocp.dims.N == 400
