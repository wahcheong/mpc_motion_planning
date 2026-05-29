function params = create_scenario()
    % Simulation parameters
    params.sim.dt = 0.05; % simulation time step [s]
    params.sim.simDuration = 20.0; % total simulation duration [s]

    % Vehicle parameters
    params.vehicle.L = 2.8; % vehicle wheelbase [m]
    params.vehicle.vMin = 0.0; % minimum vehicle speed [m/s]
    params.vehicle.vMax = 35.0; % maximum vehicle speed [m/s]
    params.vehicle.minSteeringAngle = deg2rad(-30); % minimum steering angle [rad]
    params.vehicle.maxSteeringAngle = deg2rad(30); % maximum steering angle [rad]
    params.vehicle.x0 = [0; 0; 0; 10; 0]; % initial state [x; y; psi; v; delta]

    % Scenario / reference path generation parameters
    params.scenario.xEnd = 180; % end position of reference path [m]
    params.scenario.dxRef = 0.5; % reference path spacing [m]
    params.scenario.laneWidth = 3.5; % lateral shift magnitude for lane shape [m]
    params.scenario.xShiftCenter = 70; % x location where path shifts laterally [m]
    params.scenario.shiftSharpness = 0.07; % sharpness of the lateral shift in the path
    params.scenario.vBase = 14; % base reference speed [m/s]
    params.scenario.vMinCurve = 8; % minimum reference speed in curves [m/s]
    params.scenario.vCurveGain = 35; % speed reduction gain versus curvature

    % MPC tuning and horizon parameters
    params.mpc.N = 20; % MPC prediction horizon length
    params.mpc.Q = diag([20, 15, 1.5, 1.0]); % state error weight matrix for running cost
    %    [e_y, e_psi, e_v, e_delta]
    params.mpc.Qf = diag([40, 25, 3.0, 2.0]); % terminal state weight matrix
    params.mpc.R = diag([0.5, 0.8]); % control effort weight matrix [a, delta_rate]
    params.mpc.Rd = diag([0.2, 0.4]); % control change rate weight matrix

    % Control limits for the MPC problem
    params.mpc.aMin = -4.0; % minimum longitudinal acceleration [m/s^2]
    params.mpc.aMax = 2.5; % maximum longitudinal acceleration [m/s^2]
    params.mpc.minSteeringRate = deg2rad(-35); % minimum steering rate [rad/s]
    params.mpc.maxSteeringRate = deg2rad(35); % maximum steering rate [rad/s]
    params.mpc.regularization = 1e-6; % Hessian regularization for numerical stability
end
