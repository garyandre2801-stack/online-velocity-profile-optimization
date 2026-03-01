
from acados_template import AcadosOcpSolver

def configure_solver(ocp, solver_params=None, **kwargs):
    """
    Initialize solver of the OCP (Optimal Control Problem) and return the configured solver.
    Parameters can be provided via solver_params dict (from YAML or other config).
    """
    if solver_params is None:
        solver_params = {}

    # QP and NLP solver options
    ocp.solver_options.qp_solver = solver_params.get('qp_solver', 'PARTIAL_CONDENSING_HPIPM')
    ocp.solver_options.nlp_solver_type = solver_params.get('nlp_solver_type', 'SQP')
    ocp.solver_options.regularize_method = solver_params.get('regularize_method', 'MIRROR')
    ocp.solver_options.qp_solver_iter_max = solver_params.get('qp_solver_iter_max', 100)
    ocp.solver_options.nlp_solver_max_iter = solver_params.get('nlp_solver_max_iter', 800)
    ocp.solver_options.globalization = solver_params.get('globalization', 'FIXED_STEP')
    ocp.solver_options.globalization_fixed_step_length = solver_params.get('globalization_fixed_step_length', 1.0)
    ocp.solver_options.globalization_alpha_min = solver_params.get('globalization_alpha_min', 0.05)
    ocp.solver_options.globalization_alpha_reduction = solver_params.get('globalization_alpha_reduction', 0.7)
    ocp.solver_options.ext_cost_num_hess = solver_params.get('ext_cost_num_hess', True)

    # SQP solver tolerance
    ocp.solver_options.nlp_solver_tol_stat = solver_params.get('nlp_solver_tol_stat', 5e-3)
    ocp.solver_options.nlp_solver_tol_eq = solver_params.get('nlp_solver_tol_eq', 5e-3)
    ocp.solver_options.nlp_solver_tol_ineq = solver_params.get('nlp_solver_tol_ineq', 5e-3)
    ocp.solver_options.nlp_solver_tol_comp = solver_params.get('nlp_solver_tol_comp', 5e-3)
    # QP solver tolerance
    ocp.solver_options.qp_solver_tol_stat = solver_params.get('qp_solver_tol_stat', 1e-3)
    ocp.solver_options.qp_solver_tol_eq = solver_params.get('qp_solver_tol_eq', 1e-3)
    ocp.solver_options.qp_solver_tol_ineq = solver_params.get('qp_solver_tol_ineq', 1e-3)
    ocp.solver_options.qp_solver_tol_comp = solver_params.get('qp_solver_tol_comp', 1e-3)

    # Integrator options
    ocp.solver_options.integrator_type = solver_params.get('integrator_type', 'IRK')
    ocp.solver_options.sim_method_num_stages = solver_params.get('sim_method_num_stages', 4)
    ocp.solver_options.sim_method_num_steps = solver_params.get('sim_method_num_steps', 1)
    ocp.solver_options.sim_method_newton_iter = solver_params.get('sim_method_newton_iter', 3)
    ocp.solver_options.tf = solver_params.get('tf', 800)

    solver = AcadosOcpSolver(ocp)
    return solver