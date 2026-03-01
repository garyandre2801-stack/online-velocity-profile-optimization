# Frenet Optimization Velocity

A Python library for time-optimal velocity planning along a raceline using a Frenet-frame dynamic model, CasADi, and acados. It builds an optimal control problem (OCP) that minimizes time and jerk while enforcing vehicle dynamics and g-g-g constraints, then solves it to produce an optimized velocity profile and raceline states.

This repository contains the core model construction, solver configuration, and helper utilities used to integrate the optimizer into a larger racing/trajectory stack.

## ✨ Key features

- **Frenet-frame OCP** for longitudinal velocity planning with jerk control.
- **CasADi symbolic model** with auxiliary kinematic/dynamic equations.
- **acados solver setup** with configurable SQP/QP settings.
- **GGGV constraints** via interpolated tire/acceleration limits.
- **Raceline post-processing** to compute optimized states and time vector.

## 📦 Package layout

```
src/frenet_optimization_velocity/
	config/                # Default configuration (YAML)
	dynamics/              # CasADi model definition
	helpers/               # Interpolators, utilities, solver stats
	interface/             # Public API for solver setup + optimization
	ocp/                   # OCP definition and solver configuration
	solver/                # OCP solve + optimized raceline builder
```

## 🔧 Installation

### From PyPI

Install with:

```bash
pip install frenet-optimization-velocity
```

### Dependencies

The core dependencies are declared in `setup.py`:

- `numpy`
- `casadi`
- `acados_template`

> **Note:** `casadi` installs from PyPI, but `acados_template` requires a local acados installation (it is not available on PyPI). Make sure the acados Python interface is available in your environment before importing this package.

If you install from PyPI, `pip` will not automatically fetch `acados_template`. You must install acados separately and ensure `acados_template` is on your `PYTHONPATH`.

## ✅ Quickstart

The public entry points live in `frenet_optimization_velocity.interface`.

### 1) Initialize a solver

**Required arguments:**

- `track_handler`: track geometry and curvature provider (see Data contracts).
- `gggv_path`: path to the GGGV data folder (use a `pathlib.Path`).
- `vehicle_params`: dict with scaling and limits (see Data contracts).
- `config_path`: optional path to a YAML file; use `None` to load the package default.

```python
from frenet_optimization_velocity.interface.solver_initializer import initialize_solver

ocp, solver = initialize_solver(
		track_handler=track_handler,
		gggv_path=gggv_path,              # pathlib.Path pointing to GGGV data folder
		vehicle_params=vehicle_params,    # dict with vehicle limits/scales
		config_path=None,                 # use default packaged config
)
```

### 2) Optimize a raceline

**Required arguments:**

- `raceline`: dict with `*_post` arrays (see Data contracts).
- `horizon`: time horizon in seconds for the optimized output window.
- `s_dot_start`, `s_ddot_start`: initial longitudinal speed and acceleration along $s$.
- `ggg_scale`: array of per-step multipliers applied to the GGGV envelope (e.g., all ones = full grip; values < 1.0 reduce grip). Provide as a NumPy array with length `N+1` matching the OCP horizon.
- `vel_max`: per-step maximum speed limits. Provide as a NumPy array with length `N+1` in the same units as your raceline data.

```python
from frenet_optimization_velocity.helpers.casadi_helpers import CasadiHelpers
from frenet_optimization_velocity.interface.optimizer import optimize_raceline

casadi_helper = CasadiHelpers(track_handler=track_handler)

opt_raceline = optimize_raceline(
		casadi_helper=casadi_helper,
		raceline=raceline,
		solver=solver,
		ocp=ocp,
		horizon=horizon,
		s_dot_start=s_dot_start,
		s_ddot_start=s_ddot_start,
		ggg_scale=ggg_scale,
		vel_max=vel_max,
)
```

### Output

`optimize_raceline` returns an updated raceline dictionary with the optimized signals:

- `t_post`
- `s_post`, `s_dot_post`, `s_ddot_post`
- `n_post`, `n_dot_post`, `n_ddot_post`
- `V_post`, `ax_post`, `ay_post`, `chi_post`
- `x`, `y`, `z`

## 📚 Data contracts

### `track_handler`

The `track_handler` object is expected to provide the following methods used by `CasadiHelpers`:

- `s_coord()`, `ref_line_x()`, `ref_line_y()`, `ref_line_z()`
- `theta()`, `mu()`, `phi()`
- `trackwidth_right()`, `trackwidth_left()`
- `omega_x()`, `omega_y()`, `omega_z()`
- `d_omega_x()`, `d_omega_y()`, `d_omega_z()`
- `sn2cartesian(s, n)`

The reference implementation used in this project comes from the TUMFTM `TAM__common` repository:
https://github.com/TUMFTM/TAM__common

### `raceline` dictionary

The optimizer consumes a raceline dictionary with the following *post-processed* entries (see `solver/ocp_solver.py`):

- `s_post`, `n_post`, `chi_post`
- `s_dot_post`, `s_ddot_post`
- `n_dot_post`, `n_ddot_post`

Example of the required fields:

```python
raceline["t_post"] = t_rl
raceline["n_post"] = n_rl
raceline["n_dot_post"] = n_rl_dot
raceline["n_ddot_post"] = n_rl_ddot
raceline["s_post"] = s_rl
raceline["s_dot_post"] = s_rl_dot
raceline["s_ddot_post"] = s_rl_ddot
raceline["V_post"] = v_rl
raceline["chi_post"] = chi_rl
raceline["ax_post"] = ax_rl
raceline["ay_post"] = ay_rl
```

### `vehicle_params` config yaml

Minimum required keys used by the interpolator and constraints:

- `ax_max_scale`, `ax_min_scale`, `ay_scale`
- `ax_machine_limits`
- `gg_exponent_ax_pos`, `gg_exponent_ax_neg`

You can store these in a YAML file and load them as a dict before calling `initialize_solver`.

Example `vehicle_params.yaml`:

```
vehicle_params:
	total_width: 1.95
	h: 0.47
	ax_machine_limits: [6.0, 5.0, 4.0, 3.0, 2.0, 1.0, 1.0, 1.0, 1.0, 1.0]
	ax_max_scale: 1.0
	ax_min_scale: 1.0
	ay_scale: 1.0
	gg_exponent_ax_pos: 1.35
	gg_exponent_ax_neg: 1.35
```

Loading example:

```python
import yaml

with open("vehicle_params.yaml", "r") as f:
	vehicle_params = yaml.safe_load(f)["vehicle_params"]
```

### `gggv_path`

The GGGV folder must contain the following NumPy arrays:

- `v_list.npy`, `g_list.npy`, `gg_exponent.npy`
- `ax_min.npy`, `ax_max.npy`, `ay_max.npy`

Example folder structure:

```
velocity_frame/
	v_list.npy
	g_list.npy
	gg_exponent.npy
	ax_min.npy
	ax_max.npy
	ay_max.npy
	alpha_list.npy
	rho.npy
```

## ⚙️ Configuration

The default configuration is stored in `src/frenet_optimization_velocity/config/config.yaml` and is loaded automatically when `config_path=None` in `initialize_solver`.

It includes:

- **Model parameters** (weights, simplifications in dynamics)
- **Solver parameters** (SQP/QP settings, tolerances, integrator settings)

You can pass a custom YAML file via `config_path` to override defaults.

## 🧪 Tests

Tests are organized under `tests/` by module (`dynamics`, `helpers`, `interface`, `ocp`, `solver`). If you add tests, you can run them with your preferred test runner (e.g., `pytest`).

## 🔍 How it works (high-level)

1. **Symbolic model**: `dynamics/symbolic_model_components.py` defines state, control, and parameter symbols and constructs dynamics, costs, and constraints.
2. **Model builder**: `dynamics/acados_model_builder.py` wires the CasADi expressions into an `AcadosModel`.
3. **OCP definition**: `ocp/ocp_builder.py` sets OCP dimensions, cost, and constraint structure.
4. **Solver configuration**: `ocp/ocp_configurer.py` applies solver options and creates the acados solver.
5. **Solve + post-process**: `solver/ocp_solver.py` injects raceline parameters, solves, and `solver/opt_rl_builder.py` builds the optimized raceline.

## 📝 Notes & tips

- The OCP is configured for $N=400$ shooting intervals by default (see `ocp_builder.py`).
- The solver changes time steps based on the raceline horizon, keeping $N$ fixed.
- Set `vel_max` and `ggg_scale` at runtime for scenario-specific limits.

## 🧭 Development

- Source code lives in `src/frenet_optimization_velocity`.
- Build artifacts live in `build/`.
- Packaging configuration: `setup.py`, `setup.cfg`.

### Editable install (contributors)

If you’re contributing or developing locally:

```bash
pip install -e .
```

## 📦 Build & publish (PyPI)

1. Update version and metadata in `pyproject.toml` (and `setup.py` if needed).
2. Build the distribution.
3. Upload to PyPI using `twine`.

```bash
python -m build
twine upload dist/*
```

After publishing, users can install with:

```bash
pip install frenet-optimization-velocity
```

## 📄 License

See `LICENSE` for details.
