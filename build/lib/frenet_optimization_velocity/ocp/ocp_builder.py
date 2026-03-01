from acados_template import AcadosOcp
import numpy as np

def define_ocp(model, **kwargs):
    """
    Define the OCP (Optimal Control Problem) and return the configured OCP object.
    """

    w_slack_gg = kwargs.get('w_slack_gg', 1.0)
    w_slack_under = kwargs.get('w_slack_under', 0.01)
    w_slack_lim = kwargs.get('w_slack_lim', 0.01)

    # Initialize the OCP
    ocp = AcadosOcp()
    ocp.model = model

    # Set the dimensions in x, u and p
    ocp.dims.nx = 2
    ocp.dims.nu = 1
    ocp.dims.nx_next = 2
    ocp.dims.N = 400
    ocp.dims.np = 9

    # Set the parameter values
    ocp.parameter_values = np.empty(9)

    # Set the constraint's dimensions
    ocp.dims.nh = 5
    ocp.dims.nsh = 5
    ocp.dims.nh_e = 5
    ocp.dims.nsh_e = 5

    # Set the cost type
    ocp.cost.cost_type = 'EXTERNAL'

    # Set the initial state
    ocp.constraints.x0 = np.array([5.0,0])

    # Set the input constraints
    ocp.constraints.idxbu = np.array([0]) 
    ocp.constraints.lbu = np.array([-70])
    ocp.constraints.ubu = np.array([70])

    # nonlinear constraints
    ocp.constraints.lh = np.array([
            0.0 # adherence radius - rho
    ])
    ocp.constraints.uh = np.array([
            100 # adherence radius - rho
    ])

    ocp.constraints.Jsh = np.array(
            [[1.0]]
    )

    # weights for slack variables (n and rho)
    ocp.cost.Zl = np.array([ w_slack_gg])
    ocp.cost.zl = ocp.cost.Zl / 1
    ocp.cost.Zu = np.array([ w_slack_gg])
    ocp.cost.zu = ocp.cost.Zu / 1

    ocp.constraints.lh = np.array([
            0.0,  # ay
            0.0,  # ax tire
            0.0,  # ax engine
            0.0,  # V < V_rl
            0.0,  # speed limit
        ])
    ocp.constraints.uh = np.array([
            100.0, # ay
            1.00,  # ax tire
            100.0, # ax engine
            100.0, # V < V_rl
            100.0, # speed limit
        ])
    ocp.constraints.lh_e = np.array([
            0.0,  # ay
            0.0,  # ax tire
            0.0,  # ax engine
            0.0,  # V < V_rl
            0.0,  # speed limit
        ])
    ocp.constraints.uh_e = np.array([
            100.0, # ay
            1.00,  # ax tire
            100.0, # ax engine
            100.0, # V < V_rl
            100.0  # speed limit
        ])


    ocp.constraints.Jsh = np.eye(5)
    ocp.constraints.Jsh_e=np.eye(5)
    ocp.cost.Zl = np.array([ w_slack_gg  , w_slack_gg*10  , w_slack_gg,w_slack_under,w_slack_lim])
    ocp.cost.zl = np.array([ w_slack_gg/10  , w_slack_gg*10/10  , w_slack_gg/10,w_slack_under/10,w_slack_lim])
    ocp.cost.Zl_e = np.array([ w_slack_gg  , w_slack_gg*10  , w_slack_gg,w_slack_under,w_slack_lim])
    ocp.cost.zl_e = np.array([ w_slack_gg/10  , w_slack_gg*10/10  , w_slack_gg/10,w_slack_under/10,w_slack_lim])
    ocp.cost.Zu = np.array([ w_slack_gg  , w_slack_gg*10 , w_slack_gg,w_slack_under,w_slack_lim])
    ocp.cost.zu = np.array([ w_slack_gg/10  , w_slack_gg*10/10  , w_slack_gg/10,w_slack_under/10,w_slack_lim])
    ocp.cost.Zu_e = np.array([ w_slack_gg  , w_slack_gg*100 , w_slack_gg,w_slack_under,w_slack_lim])
    ocp.cost.zu_e = np.array([ w_slack_gg/10  , w_slack_gg*100/10  , w_slack_gg/10,w_slack_under/10,w_slack_lim])


    return ocp