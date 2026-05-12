# Autonomous Driving Trajectory Planning with MPC (MATLAB)

This project simulates autonomous vehicle trajectory planning and tracking using a Model Predictive Control (MPC) approach with a kinematic bicycle model.

## What this includes

- Global reference road generation (smooth lane-change profile)
- Local trajectory extraction along prediction horizon
- Linearized error-state MPC for steering + acceleration commands
- Nonlinear vehicle simulation using a kinematic bicycle model
- Constraint handling for steering angle, steering rate, acceleration, and speed
- Plots and animation

## Project structure

- `run_simulation.m` - main entry point
- `create_scenario.m` - scenario, vehicle, and MPC parameter setup
- `build_reference_path.m` - global reference path generation
- `get_horizon_reference.m` - local horizon reference from current progress
- `linearize_error_model.m` - discrete-time linearized error dynamics
- `solve_mpc.m` - quadratic MPC solve (with fallback when `quadprog` is unavailable)
- `simulate_vehicle.m` - nonlinear kinematic bicycle propagation
- `visualize_results.m` - plotting and animation

## Requirements

- MATLAB R2020b or newer recommended
- Optimization Toolbox optional:
  - If available, `quadprog` is used for constrained QP
  - Without it, the solver falls back to a regularized unconstrained solution + input clipping

## How to run

1. Open MATLAB.
2. Change directory to this folder:
   - `cd('path/to/matlab_mpc_simulation')`
3. Run:
   - `run_simulation`

## Notes

- This is a trajectory planning + tracking simulation in one loop.
- The planner follows a smooth target lane-change path; it is easy to swap in other references.
- For obstacle-aware planning extensions, add obstacle constraints/costs in `solve_mpc.m` and update reference generation logic.
