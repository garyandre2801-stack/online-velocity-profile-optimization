from frenet_optimization_velocity.helpers.casadi_helpers import CasadiHelpers
from acados_template import AcadosOcp, AcadosOcpSolver
import numpy as np
import copy



def solve_ocp(
    casadi_helper : CasadiHelpers,
    raceline : dict,
    solver: AcadosOcpSolver,
    ocp : AcadosOcp,
    s_dot_start : float,
    s_ddot_start : float,
    vel_max : float,
    ggg_scale : float,

):  
    """
    Solve the OCP with the given parameters.
    """
    
    # Deepcopy to recalculated other parameters
    off_raceline = copy.deepcopy(raceline)

    # Number of shooting intervals taken from the model
    N=ocp.dims.N

    # Get postprocessed raceline
    s_raceline = off_raceline['s_post']
    s_raceline=np.unwrap(s_raceline,discont=casadi_helper.track_handler.s_coord()[-1]/2,period=casadi_helper.track_handler.s_coord()[-1])
    s_dot_raceline = off_raceline['s_dot_post']
    s_ddot_raceline = off_raceline['s_ddot_post']

    n_raceline = off_raceline['n_post']
    n_dot_raceline = off_raceline['n_dot_post']
    n_ddot_raceline = off_raceline['n_ddot_post']
    chi_raceline = off_raceline['chi_post']

    # Set the optimized spatial horizon in equidistant way
    s_opt=np.linspace(s_raceline[0],s_raceline[-1],N+1)

    # Interpolate the lateral offset for the optimized horizon s_opt
    n_opt=np.interp(s_opt,s_raceline,n_raceline,period=casadi_helper.track_handler.s_coord()[-1])

    # Interpolate the raceline data for the new equidistant s_new
    s_dot_interp_raceline = np.interp(s_opt,s_raceline,s_dot_raceline,period=casadi_helper.track_handler.s_coord()[-1])
    n_dot_interp_raceline = np.interp(s_opt,s_raceline,n_dot_raceline,period=casadi_helper.track_handler.s_coord()[-1])
    s_ddot_interp_raceline = np.interp(s_opt,s_raceline,s_ddot_raceline,period=casadi_helper.track_handler.s_coord()[-1])
    n_ddot_interp_raceline = np.interp(s_opt,s_raceline,n_ddot_raceline,period=casadi_helper.track_handler.s_coord()[-1])
    chi_interp_raceline = np.interp(s_opt,s_raceline,chi_raceline,period=casadi_helper.track_handler.s_coord()[-1])

    omega_z_opt=np.array(casadi_helper.Omega_z_interpolator(s_opt).full()).flatten()
    omega_y_opt=np.array(casadi_helper.Omega_y_interpolator(s_opt).full()).flatten()
    omega_x_opt=np.array(casadi_helper.Omega_x_interpolator(s_opt).full()).flatten()
    dOmega_z_opt = np.array(casadi_helper.dOmega_z_interpolator(s_opt).full()).flatten()

    # Calculate the initial conditions for the solver
    n_dot_start=n_dot_interp_raceline[0]/s_dot_interp_raceline[0] * s_dot_start

    n_ddot_start = ((n_ddot_interp_raceline[0])/(s_dot_interp_raceline[0]**1)-(n_dot_interp_raceline[0]*s_ddot_interp_raceline[0])/(s_dot_interp_raceline[0]**2))*(s_dot_start**1)+(n_dot_interp_raceline[0]/s_dot_interp_raceline[0])*s_ddot_start
    
    v_start = np.sqrt((1.0 - omega_z_opt[0] * n_opt[0]) ** 2 * s_dot_start**2 + n_dot_start**2)
    
    ax_start= (
            1
            / np.sqrt(s_dot_start**2 * (1.0 - omega_z_opt[0] * n_opt[0]) ** 2 + n_dot_start**2)
            * (
                s_dot_start * s_ddot_start * (1.0 - omega_z_opt[0] * n_opt[0]) ** 2
                - s_dot_start**2
                * (1.0 - omega_z_opt[0] * n_opt[0])
                * (dOmega_z_opt[0] * s_dot_start * n_opt[0] + omega_z_opt[0] * n_dot_start)
                + n_dot_start * n_ddot_start
            )
        )
    
    # Change dynamically the spatial horizon of the solver according to s_new, however N remains same
    solver.set_new_time_steps(np.diff(s_opt))
    
    # Set the initial condition in the solver
    solver.set(0,'x',np.array([v_start,ax_start]))
    solver.set(0,'lbx',np.array([v_start,ax_start]))
    solver.set(0,'ubx',np.array([v_start,ax_start]))


    # Set the parameters in the solver
    for i in range(N+1):

        solver.set(i,'p',
                    np.array([s_opt[i],
                    n_opt[i],
                    s_dot_interp_raceline[i],
                    n_dot_interp_raceline[i],
                    s_ddot_interp_raceline[i],
                    n_ddot_interp_raceline[i],
                    chi_interp_raceline[i],
                    ggg_scale,
                    vel_max]))

    # solve the ocp
    exit_status=solver.solve()

    if exit_status != 0:
        print("The solver did not converge!")
        primal_res = solver.get_residuals()
        
        print(f"Primal residual: {primal_res}")
             
    else:
        print("Optimal solution found!")


    nlp_iter=solver.get_stats("nlp_iter")
    runtime_ms = solver.get_stats("time_tot")
    sqp_iter = solver.get_stats("sqp_iter")
    qp_iter = solver.get_stats("qp_iter")

    print(f"OCP runtime from ACADOS statistics: {runtime_ms:.3f} seconds or at {1/runtime_ms:.1f} Hz")
    
    return solver, casadi_helper, n_dot_start, n_ddot_start

    