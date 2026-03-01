import numpy as np
import copy

def calc_time_vector(
            track_handler,
            raw_raceline: dict,

    ):
    """
    Calculate the time vector for the given racing line.
    """
    raceline = copy.deepcopy(raw_raceline)
    # calculate approximate time vector of racing line
    rl_xyz = track_handler.sn2cartesian(raceline['s'], raceline['n'])
    rl_ds = np.sqrt(np.diff(rl_xyz[:, 0]) ** 2 + np.diff(rl_xyz[:, 1]) ** 2)
    V_mean = (raceline['V'][:-1] + raceline['V'][1:]) / 2.0
    t_vector = np.concatenate((np.array([0.0]), np.cumsum(rl_ds / V_mean)))

    return t_vector