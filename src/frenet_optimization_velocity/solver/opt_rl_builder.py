from acados_template import AcadosOcpSolver
from frenet_optimization_velocity.helpers.casadi_helpers import CasadiHelpers
from frenet_optimization_velocity.helpers.utils import calc_time_vector
import numpy as np
import copy

def build_opt_rl(
        solver: AcadosOcpSolver,
        casadi_helper: CasadiHelpers,
        N: int,
        s_dot_start: float,
        s_ddot_start: float,
        n_dot_start: float,
        n_ddot_start: float,
        horizon: float,
        off_raceline: dict,
    ):   
    """
    Build the optimal reference line (RL) for the vehicle using the provided solver and parameters.
    """
    # Create arrays to save the OCP solution
    v_opt=np.zeros(N+1)
    ax_opt=np.zeros(N+1)
    jx_opt=np.zeros(N)
    s_opt=np.zeros(N+1)
    n_opt=np.zeros(N+1)
    s_dot_off=np.zeros(N+1)
    n_dot_off=np.zeros(N+1)
    s_ddot_off=np.zeros(N+1)
    n_ddot_off=np.zeros(N+1)
    chi_opt=np.zeros(N+1)

    # Get optimized velocity and acceleration
    for i in range(N+1):
        v_opt[i]=solver.get(i,'x')[0]
        ax_opt[i]=solver.get(i,'x')[1]

    # Get optimized jerk
    for i in range(N):
        jx_opt[i]=solver.get(i,'u')[0]

    # Get parameters of offline raceline
    for i in range(N+1):
        s_opt[i]=solver.get(i,'p')[0]
        n_opt[i]=solver.get(i,'p')[1]
        s_dot_off[i]=solver.get(i,'p')[2]
        n_dot_off[i]=solver.get(i,'p')[3]
        s_ddot_off[i]=solver.get(i,'p')[4]
        n_ddot_off[i]=solver.get(i,'p')[5]
        chi_opt[i]=solver.get(i,'p')[6]

    # Get Omegas from CasadiHelper
    omega_z_opt=np.array(casadi_helper.Omega_z_interpolator(s_opt).full()).flatten()
    omega_x_opt=np.array(casadi_helper.Omega_x_interpolator(s_opt).full()).flatten()
    dOmega_z_opt = np.array(casadi_helper.dOmega_z_interpolator(s_opt).full()).flatten()
      
    # Simplified new optimized raceline to get t array
    simplified_raceline = {
    's': s_opt,
    'n': n_opt,
    'V' : v_opt,
    }

    # Calculate time vector
    t_opt = calc_time_vector(track_handler=casadi_helper.track_handler,
                                         raw_raceline=simplified_raceline)

    # Calculate spatial derivatives
    s_dot_opt = (v_opt * np.cos(chi_opt)) / (1.0 - n_opt * omega_z_opt)
    s_dot_opt[0] = s_dot_start

    w = n_opt * omega_x_opt * s_dot_opt

    v_dot=ax_opt
    
    chi_dot=np.gradient(chi_opt,s_opt)*s_dot_opt*0

    n_dot_opt = (n_dot_off/s_dot_off)*s_dot_opt
    n_dot_opt[0]=n_dot_start
 
    s_ddot_opt = (v_dot * np.cos(chi_opt) - v_opt * np.sin(chi_opt) *
                              chi_dot) / (1.0 - n_opt * omega_z_opt) - \
                             (v_opt * np.cos(chi_opt) * (- n_dot_opt * omega_z_opt - n_opt * dOmega_z_opt * s_dot_opt)) / (1.0 - n_opt * omega_z_opt)**2
    s_ddot_opt[0] = s_ddot_start

    n_ddot_opt = ((n_ddot_off)/(s_dot_off**1)-(n_dot_off*s_ddot_off)/(s_dot_off**2))*(s_dot_opt**1)+(n_dot_off/s_dot_off)*s_ddot_opt
    n_ddot_opt[0] = n_ddot_start

    # Calculate lateral acceleration
    ay_opt=(
            1
            / np.sqrt(s_dot_opt**2 * (1.0 - omega_z_opt * n_opt) ** 2 + n_dot_opt**2)
            * (
                s_dot_opt
                * n_dot_opt
                * (dOmega_z_opt * s_dot_opt * n_opt + 2.0 * omega_z_opt * n_dot_opt)
                - s_ddot_opt * n_dot_opt * (1.0 - omega_z_opt * n_opt)
                + s_dot_opt**3 * omega_z_opt * (1 - omega_z_opt * n_opt) ** 2
                + s_dot_opt * n_ddot_opt * (1.0 - omega_z_opt * n_opt)
            )
        )

    # Convert to Cartesian coordinates
    raceline_cartesian = casadi_helper.track_handler.sn2cartesian(simplified_raceline['s'], simplified_raceline['n'])

    # Delete data after 1.5*T
    idx = np.where(t_opt > 1.5 * horizon)
    t_opt=np.delete(t_opt, idx[0][1:])
    s_opt=np.delete(s_opt,idx[0][1:])
    s_dot_opt=np.delete(s_dot_opt,idx[0][1:])
    s_ddot_opt=np.delete(s_ddot_opt,idx[0][1:])
    n_opt=np.delete(n_opt,idx[0][1:])
    n_dot_opt=np.delete(n_dot_opt,idx[0][1:])
    n_ddot_opt=np.delete(n_ddot_opt,idx[0][1:])
    v_opt=np.delete(v_opt,idx[0][1:])
    chi_opt=np.delete(chi_opt,idx[0][1:])
    ax_opt=np.delete(ax_opt,idx[0][1:])
    ay_opt=np.delete(ay_opt,idx[0][1:])


    # Deepcopy to recalculated other parameters
    opt_raceline = copy.deepcopy(off_raceline)


    opt_raceline["t_post"] = t_opt
    opt_raceline["n_post"] = n_opt
    opt_raceline["n_dot_post"] = n_dot_opt
    opt_raceline["n_ddot_post"] = n_ddot_opt
    opt_raceline["s_post"] = s_opt
    opt_raceline["s_dot_post"] = s_dot_opt
    opt_raceline["s_ddot_post"] = s_ddot_opt
    opt_raceline["V_post"] = v_opt
    opt_raceline["chi_post"] = chi_opt
    opt_raceline["ax_post"] = ax_opt
    opt_raceline["ay_post"] = ay_opt
    opt_raceline["x"] = raceline_cartesian[:,0]
    opt_raceline["y"] = raceline_cartesian[:,1]
    opt_raceline["z"] = raceline_cartesian[:,2]

    return opt_raceline