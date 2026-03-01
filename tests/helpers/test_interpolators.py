import pytest


@pytest.mark.usefixtures("gggv_dir", "vehicle_params")
def test_create_acc_interpolators(gggv_dir, vehicle_params):
    ca = pytest.importorskip("casadi")

    from frenet_optimization_velocity.helpers.interpolators import create_acc_interpolators

    acc_interp, ax_machine_interp = create_acc_interpolators(gggv_path=str(gggv_dir), vehicle_params=vehicle_params)

    out = acc_interp(ca.DM([5.0, 0.0]))
    assert out.numel() == 4

    ax_machine = ax_machine_interp(ca.DM([10.0]))
    assert ax_machine.numel() == 1
