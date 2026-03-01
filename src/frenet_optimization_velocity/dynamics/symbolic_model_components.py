import casadi as ca
import numpy as np
from frenet_optimization_velocity.helpers.interpolators import create_acc_interpolators

def define_symbolic_variables():
    """
    Define symbolic variables CasADi. 
    """

    vars = {}

    # State variables
    vars['V'] = ca.MX.sym('V')  # Velocity
    vars['ax'] = ca.MX.sym('ax')  # Longitudinal acceleration

    # Control variables
    vars['jx'] = ca.MX.sym('jx')  # Longitudinal jerk

    # Dynamic parameters
    vars['s'] = ca.MX.sym('s')  # Longitudinal position
    vars['n'] = ca.MX.sym('n')  # Lateral position
    vars['s_dot_rl'] = ca.MX.sym('s_dot_rl')  # Longitudinal velocity from offline RL
    vars['n_dot_rl'] = ca.MX.sym('n_dot_rl')  # Lateral velocity from offline RL
    vars['s_ddot_rl'] = ca.MX.sym('s_ddot_rl')  # Longitudinal acceleration from offline RL
    vars['n_ddot_rl'] = ca.MX.sym('n_ddot_rl')  # Lateral acceleration from offline RL
    vars['chi'] = ca.MX.sym('chi')  # Heading angle from offline RL
    vars['gg_scale'] = ca.MX.sym('gg_scale')  # Updated gg_scale
    vars['v_l'] = ca.MX.sym('v_l')  # Speed limit

    # CasADi vectors 
    vars['x'] = ca.vertcat(vars['V'], vars['ax'])  # State vector
    vars['u'] = ca.vertcat(vars['jx'])  # Control vector
    vars['p'] = ca.vertcat( vars['s'], vars['n'],
                            vars['s_dot_rl'], vars['n_dot_rl'],
                            vars['s_ddot_rl'], vars['n_ddot_rl'],
                            vars['chi'], vars['gg_scale'], vars['v_l'])  # Parameter vector
    
    vars['xdot'] = ca.MX.sym('xdot', 2)  # Derivative of state variables

    return vars

def compute_auxiliary_equations(vars, casadi_helpers):
    """
    Compute auxiliary equations based on symbolic variables. These equations are used in dynamic models with the help of interpolators and auxiliary functions.
    """
    # Extract symbolic variables
    s = vars['s']
    n = vars['n']
    V = vars['V']
    ax = vars['ax']
    chi = vars['chi']

    # Interpolators for angles and derivatives
    omega_x = casadi_helpers.Omega_x_interpolator(s)
    omega_y = casadi_helpers.Omega_y_interpolator(s)
    omega_z = casadi_helpers.Omega_z_interpolator(s)
    domega_z = casadi_helpers.dOmega_z_interpolator(s)

    # Compute frenet coordinates derivatives
    s_dot = (V * ca.cos(chi)) / (1.0 - n * omega_z)
    n_dot = (vars['n_dot_rl'] / vars['s_dot_rl']) * s_dot

    # Compute heading angle derivative, we assume it is zero when racing line is used as reference line
    chi_dot = ca.gradient(chi, s) * s_dot * 0  

    # Frenet coordinates accelerations
    s_ddot = (ax * np.cos(chi) - V * np.sin(chi) * chi_dot) / (1.0 - n * omega_z) \
             - (V * np.cos(chi) * (-n_dot * omega_z - n * domega_z * s_dot)) / (1.0 - n * omega_z) ** 2

    n_ddot = ((vars['n_ddot_rl']) / (vars['s_dot_rl'] ** 1) - (vars['n_dot_rl'] * vars['s_ddot_rl']) / (vars['s_dot_rl'] ** 2)) * (s_dot ** 1) + (vars['n_dot_rl'] / vars['s_dot_rl']) * s_ddot

    # Lateral acceleration ay
    ay = (
            1
            / np.sqrt(s_dot**2 * (1.0 - omega_z * n) ** 2 + n_dot**2)
            * (
                s_dot
                * n_dot
                * (domega_z * s_dot * n + 2.0 * omega_z * n_dot)
                - s_ddot * n_dot * (1.0 - omega_z * n)
                + s_dot**3 * omega_z * (1 - omega_z * n) ** 2
                + s_dot * n_ddot * (1.0 - omega_z * n)
            )
        )

    aux = {
        'ay': ay,
        'omega_x': omega_x,
        'omega_y': omega_y,
        'omega_z': omega_z,
        'domega_z': domega_z,
        's_dot': s_dot,
        'n_dot': n_dot,
        'chi_dot': chi_dot,
        's_ddot': s_ddot,
        'n_ddot': n_ddot
    }

    return aux

def compute_dynamics(vars, aux):
    """
    This function computes the explicit and implicit dynamics equations based on the symbolic variables and auxiliary equations.
    """
    V = vars['V']
    ax = vars['ax']
    jx = vars['jx']
    s_dot = aux['s_dot']

    # State derivatives
    f_dV = 1.0 / s_dot * ax
    f_dax = jx / s_dot

    f_expl = ca.vertcat(f_dV, f_dax)
    dx = vars['xdot']
    f_impl = dx - f_expl

    return f_expl, f_impl

def compute_cost_expression(vars, aux, weight_jerk=0.01, weight_t=1.0):
    """
    Compute the cost expression based on the symbolic variables and auxiliary equations.
    The cost expression is a combination of the time and jerk costs.
    """
    jx = vars['jx']
    s_dot = aux['s_dot']

    cost_expr = weight_t / s_dot + weight_jerk * (jx / s_dot) ** 2
    return cost_expr

def compute_constraints(vars, aux, casadi_helpers, gggv_path, vehicle_params, neglect_w_terms=True, neglect_euler=True, neglect_centrifugal=True, neglect_w_dot=False):
    """
    Compute the constraints based on the symbolic variables, auxiliary equations, and GGGV handler.
    """
    # en vez que me den el ggggv_handler, que me den el gggv_path, ax_max_scale, ax_min_scale, ay_scale, gg_exponent
    # y con esos crear los interpolators.
    V = vars['V']
    n = vars['n']
    chi = vars['chi']
    ax = vars['ax']
    ay = aux['ay']
    s_dot = aux['s_dot']
    gg_scale = vars['gg_scale']
    v_l = vars['v_l']
    s_dot_rl = vars['s_dot_rl']


    # Calculate apparent accelerations
    ax_tilde, ay_tilde, g_tilde = casadi_helpers.calc_apparent_accelerations(
        V=V,
        n=n,
        chi=chi,
        ax=ax,
        ay=ay,
        s=vars['s'],
        h=0,  # parámetro vehículo, pasarlo si quieres
        neglect_w_omega_y=neglect_w_terms,
        neglect_w_omega_x=neglect_w_terms,
        neglect_euler=neglect_euler,
        neglect_centrifugal=neglect_centrifugal,
        neglect_w_dot=neglect_w_dot
    )

    acc_interpolator, ax_machine_interpolator = create_acc_interpolators(gggv_path=gggv_path.as_posix(), vehicle_params=vehicle_params)
    _, ax_min_new, ax_max_new, ay_max_new = ca.vertsplit(acc_interpolator(ca.vertcat(V, g_tilde)) * gg_scale)
    #_, ax_min_new, ax_max_new, ay_max_new = ca.vertsplit(gggv_handler.acc_interpolator_casadi_gg_scale(ca.vertcat(V, g_tilde), gg_scale))
    gg_exponent_new = ca.if_else(ax_tilde > 0.0, vehicle_params["gg_exponent_ax_pos"], vehicle_params["gg_exponent_ax_neg"])
    #ax_machine_interpolator = ca.interpolant('ax_machine', 'linear', [np.linspace(0.0, 90.0, 10)], ax_machine_limits)
    ax_machine = ax_machine_interpolator(V)
    ax_tire_lim = ca.if_else(ax_tilde > 0.0, ax_max_new, ax_min_new)

    con_h_expr = ca.vertcat(
        ay_max_new - ca.fabs(ay_tilde),
        (ca.power(ca.fabs(ax_tilde / ax_tire_lim), gg_exponent_new) + ca.power(ca.fabs(ay_tilde / ay_max_new), gg_exponent_new)),
        ax_machine - ax_tilde,
        s_dot_rl - s_dot,
        v_l - V
    )
    con_h_expr_e = ca.vertcat(
        ay_max_new-ca.fabs(ay_tilde),
        (ca.power(ca.fabs(ax_tilde/ax_tire_lim),gg_exponent_new)+ca.power(ca.fabs(ay_tilde/ay_max_new),gg_exponent_new)),
        ax_machine - ax_tilde,
        s_dot_rl-s_dot,
        v_l-V)


    return con_h_expr, con_h_expr_e

    

