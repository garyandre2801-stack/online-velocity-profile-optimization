from acados_template import AcadosModel
import casadi as ca

from frenet_optimization_velocity.dynamics.symbolic_model_components import (
    define_symbolic_variables,
    compute_auxiliary_equations,
    compute_dynamics,
    compute_cost_expression,
    compute_constraints
)
from frenet_optimization_velocity.helpers.casadi_helpers import CasadiHelpers


def build_acados_model(
        track_handler,
        gggv_path,
        vehicle_params,
        **kwargs,
    ):
    """
    Build an Acados model for the vehicle dynamics based on the provided track handler.
    This function defines the symbolic variables, computes the auxiliary equations, dynamics, cost expression,
    and constraints, and constructs the Acados model.
    """

    weight_jerk = kwargs.get('weight_jerk', 0.01)
    weight_t = kwargs.get('weight_t', 1.0)
    neglect_w_terms = kwargs.get('neglect_w_terms', True)
    neglect_euler = kwargs.get('neglect_euler', True)
    neglect_centrifugal = kwargs.get('neglect_centrifugal', True)
    neglect_w_dot = kwargs.get('neglect_w_dot', False)

    # Initialize CasadiHelpers instance
    casadi_helpers = CasadiHelpers(track_handler=track_handler)

    # Initialize symbolic variables
    vars = define_symbolic_variables()

    # Initialize auxiliary equations
    aux = compute_auxiliary_equations(vars=vars, casadi_helpers=casadi_helpers)

    # Compute the dynamics equations
    f_expl, f_impl = compute_dynamics(vars=vars, aux=aux)

    # Setting up the Acados model
    model = AcadosModel()
    model.name = 'vehicle_model'
    model.x = vars['x']
    model.xdot = vars['xdot']
    model.u = vars['u']
    model.p = vars['p']
    model.f_impl_expr = f_impl
    model.f_expl_expr = f_expl

    # Cost expression for time optimality and jerk
    cost_expr = compute_cost_expression(vars=vars, aux=aux, weight_jerk=weight_jerk, weight_t=weight_t)
    model.cost_expr_ext_cost = cost_expr

    # Compute constraints based on the symbolic variables, auxiliary equations, and GGGV handler
    con_h_expr, con_h_expr_e = compute_constraints(vars=vars, aux=aux, casadi_helpers=casadi_helpers, gggv_path=gggv_path,
                                     vehicle_params=vehicle_params, neglect_w_terms=neglect_w_terms, neglect_euler=neglect_euler, neglect_centrifugal=neglect_centrifugal, neglect_w_dot=neglect_w_dot)

    model.con_h_expr = con_h_expr
    model.con_h_expr_e = con_h_expr_e

    return model
