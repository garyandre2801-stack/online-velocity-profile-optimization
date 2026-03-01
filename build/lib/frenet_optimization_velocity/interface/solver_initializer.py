from frenet_optimization_velocity.dynamics.acados_model_builder import build_acados_model
from frenet_optimization_velocity.ocp.ocp_builder import define_ocp
from frenet_optimization_velocity.ocp.ocp_configurer import configure_solver
import yaml
import os
import importlib.resources as resources

def initialize_solver(
    track_handler,
    gggv_path,
    vehicle_params,
    config_path='config.yaml'
):
    """
    Initialize the solver with manual arguments and config file for other parameters.
    """
   # Load config
    if config_path is not None:
        # user-provided config
        with open(config_path, "r") as f:
            params = yaml.safe_load(f)
    else:
        # load package default config
        with resources.files("frenet_optimization_velocity.config").joinpath("config.yaml").open("r") as f:
            params = yaml.safe_load(f)

    # Split parameters for each function
    model_params = params.get('model_params', {})
    ocp_params = params.get('ocp_params', {})
    solver_params = params.get('solver_params', {})

    # Merge manual arguments into model_params
    model_params = {
        **model_params,
        'track_handler': track_handler,
        'gggv_path': gggv_path,
        'vehicle_params': vehicle_params
    }

    model = build_acados_model(**model_params)
    ocp = define_ocp(model=model, **ocp_params)
    solver = configure_solver(ocp, solver_params)

    return ocp, solver