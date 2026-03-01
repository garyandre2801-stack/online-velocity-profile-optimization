import os
import numpy as np
import casadi as ca

def create_acc_interpolators(gggv_path, vehicle_params):
    """
    Create acceleration interpolator for the given V_list, g_list and machine limits.
    """
    # Extract vehicle parameters
    ax_max_scale = vehicle_params['ax_max_scale']
    ax_min_scale = vehicle_params['ax_min_scale']
    ay_scale = vehicle_params['ay_scale']
    ax_machine_limits = np.array(vehicle_params["ax_machine_limits"])

    # Load data
    V_list = np.load(os.path.join(gggv_path, 'v_list.npy'))
    V_list = np.insert(V_list, 0, 0.0)
    g_list = np.load(os.path.join(gggv_path, 'g_list.npy'))
    g_list = np.insert(g_list, 0, 0.0)
    gg_exponent_list = np.load(os.path.join(gggv_path, 'gg_exponent.npy'))
    gg_exponent_list = np.insert(gg_exponent_list, 0, gg_exponent_list[0], axis=0)
    gg_exponent_list = np.insert(gg_exponent_list, 0, gg_exponent_list[0, 0], axis=1)
    ax_min_list = np.load(os.path.join(gggv_path, 'ax_min.npy'))
    ax_min_list = np.insert(ax_min_list, 0, ax_min_list[0], axis=0)
    ax_min_list = np.insert(ax_min_list, 0, 0.001*np.ones_like(ax_min_list[0, 1]), axis=1)
    ax_max_list = np.load(os.path.join(gggv_path, 'ax_max.npy'))
    ax_max_list = np.insert(ax_max_list, 0, ax_max_list[0], axis=0)
    ax_max_list = np.insert(ax_max_list, 0, 0.001*np.ones_like(ax_max_list[0, 1]), axis=1)
    ay_max_list = np.load(os.path.join(gggv_path, 'ay_max.npy'))
    ay_max_list = np.insert(ay_max_list, 0, ay_max_list[0], axis=0)
    ay_max_list = np.insert(ay_max_list, 0, 0.001*np.ones_like(ay_max_list[0, 1]), axis=1)

    # Create accelerations interpolator
    acc_interpolator = ca.interpolant(
        'acc_interpolator', 'linear', [V_list, g_list],
        np.array([gg_exponent_list, ax_min_list * ax_min_scale, ax_max_list * ax_max_scale, ay_max_list * ay_scale]).ravel(order='F')
    )

    ax_machine_interpolator = ca.interpolant('ax_machine', 'linear', [np.linspace(0.0, 90.0, 10)], ax_machine_limits)
    

    return acc_interpolator, ax_machine_interpolator