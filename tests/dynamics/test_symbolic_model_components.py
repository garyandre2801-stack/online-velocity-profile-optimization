import pytest


def test_symbolic_components_shapes():
    ca = pytest.importorskip("casadi")

    from frenet_optimization_velocity.dynamics.symbolic_model_components import (
        define_symbolic_variables,
        compute_auxiliary_equations,
        compute_cost_expression,
        compute_dynamics,
    )

    vars = define_symbolic_variables()

    assert vars["x"].numel() == 2
    assert vars["u"].numel() == 1
    assert vars["p"].numel() == 9

    class DummyCasadiHelpers:
        Omega_x_interpolator = staticmethod(lambda s: 0 * s)
        Omega_y_interpolator = staticmethod(lambda s: 0 * s)
        Omega_z_interpolator = staticmethod(lambda s: 0 * s)
        dOmega_z_interpolator = staticmethod(lambda s: 0 * s)

    aux = compute_auxiliary_equations(vars=vars, casadi_helpers=DummyCasadiHelpers())
    assert "ay" in aux

    f_expl, f_impl = compute_dynamics(vars=vars, aux=aux)
    assert f_expl.numel() == 2
    assert f_impl.numel() == 2

    cost_expr = compute_cost_expression(vars=vars, aux=aux, weight_jerk=0.01, weight_t=1.0)
    assert isinstance(cost_expr, ca.MX)
