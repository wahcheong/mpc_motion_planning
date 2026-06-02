% RUN_SIMULATION Main simulation script for MPC trajectory tracking.
%   This script runs a closed-loop simulation of a vehicle tracking a
%   reference path using Model Predictive Control (MPC). It initializes
%   parameters, generates the reference trajectory, simulates the vehicle
%   dynamics, and visualizes the results.
%
%   The simulation loop performs the following at each time step:
%   1. Find the closest reference point and compute tracking errors.
%   2. Extract a prediction horizon from the reference path.
%   3. Linearize the error dynamics along the horizon.
%   4. Solve the MPC quadratic program for optimal control inputs.
%   5. Simulate the nonlinear vehicle model with the computed inputs.
%   6. Log states, inputs, errors, and costs for analysis.
%
%   Finally, visualize the trajectory, errors, inputs, and performance metrics.

clear;
clc;
close all;

% Initialize parameters and generate reference path
params = create_scenario();
% Structure array for reference path with fields: x, y, psi, kappa, v
reference_path = build_reference_path(params);

% Compute number of simulation steps
Nsim = floor(params.sim.simDuration / params.sim.dt);

% Initialize vehicle state and previous control input
vehicleState = params.vehicle.x0(:); % [x; y; psi; v; delta]
prevControl = [0; 0]; % [a; delta_rate]

% Initialize logging structures
log.state = zeros(5, Nsim + 1); % Vehicle states over time
log.input = zeros(2, Nsim); % Control inputs over time
log.error = zeros(4, Nsim); % Tracking errors over time
log.idxRef = zeros(1, Nsim); % Closest reference indices
log.cost = zeros(1, Nsim); % MPC costs
log.isFallbackUsed = false(1, Nsim); % Fallback solver usage
log.state(:, 1) = vehicleState; % Set initial state

% Main simulation loop
for k = 1:Nsim
    % Step 1: Find closest reference point and compute current errors
    [closestIdx, initialError] = get_horizon_reference(vehicleState, reference_path, params.mpc.N, params.sim.dt, params.scenario.dxRef);

    % Step 2: Extract prediction horizon from reference path
    % Ensure horizon has N+1 points for state predictions (including current state)
    % If the horizon extends beyond the reference path, repeat the last point.
    horizon = reference_path(closestIdx:min(closestIdx + params.mpc.N, numel(reference_path)));

    if numel(horizon) < params.mpc.N + 1
        horizon(end + 1:params.mpc.N + 1) = horizon(end);
    end

    % Step 3: Linearize error dynamics along the horizon
    [A_sequence, B_sequence, g_sequence] = linearize_error_model(horizon, params);

    % Step 4: Solve MPC for optimal control inputs
    [optimalControl, solverInfo] = solve_mpc(initialError, prevControl, A_sequence, B_sequence, g_sequence, horizon, params);

    % Step 5: Simulate nonlinear vehicle dynamics
    vehicleState = simulate_vehicle(vehicleState, optimalControl, params);

    % Update previous control input
    prevControl = optimalControl;

    % Log current simulation data
    log.state(:, k + 1) = vehicleState;
    log.input(:, k) = optimalControl;
    log.error(:, k) = initialError;
    log.idxRef(k) = closestIdx;
    log.cost(k) = solverInfo.qpCost;
    log.isFallbackUsed(k) = solverInfo.isFallbackUsed;
end

% Visualize simulation results
visualize_results(log, reference_path, params);
