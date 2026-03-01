import os
import pytest


def test_initialize_solver_smoke(dummy_track_handler, gggv_dir, vehicle_params, tmp_path):
    acados = pytest.importorskip("acados_template")
    pytest.importorskip("casadi")

    if not (os.getenv("ACADOS_SOURCE_DIR") or os.getenv("ACADOS_INSTALL_DIR")):
        pytest.skip("acados environment not configured")

    from frenet_optimization_velocity.interface.solver_initializer import initialize_solver

    ocp, solver = initialize_solver(
        track_handler=dummy_track_handler,
        gggv_path=gggv_dir,
        vehicle_params=vehicle_params,
        config_path=None,
    )

    assert ocp is not None
    assert solver is not None
