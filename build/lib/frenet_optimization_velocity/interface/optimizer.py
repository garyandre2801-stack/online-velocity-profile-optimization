from frenet_optimization_velocity.helpers.casadi_helpers import CasadiHelpers
from acados_template import AcadosOcp, AcadosOcpSolver
from frenet_optimization_velocity.solver.ocp_solver import solve_ocp
from frenet_optimization_velocity.solver.opt_rl_builder import build_opt_rl


def optimize_raceline(
    casadi_helper : CasadiHelpers,
    raceline : dict,
    solver: AcadosOcpSolver,
    ocp : AcadosOcp,
    horizon : float,
    s_dot_start : float,
    s_ddot_start : float,
    ggg_scale: float,
    vel_max : float,
):
    """
    Optimize the given raceline using the provided solver and OCP.
    """
    
    solver, casadi_helper, n_dot_start, n_ddot_start = solve_ocp(
        casadi_helper=casadi_helper,
        raceline=raceline,
        solver=solver,
        ocp=ocp,
        s_dot_start=s_dot_start,
        s_ddot_start=s_ddot_start,
        vel_max=vel_max,
        ggg_scale=ggg_scale,
    )

    opt_raceline = build_opt_rl(
        solver=solver,
        casadi_helper=casadi_helper,
        N=ocp.dims.N,
        s_dot_start=s_dot_start,
        s_ddot_start=s_ddot_start,
        n_dot_start=n_dot_start,
        n_ddot_start=n_ddot_start,
        horizon=horizon,
        off_raceline=raceline,
    )

    return opt_raceline 