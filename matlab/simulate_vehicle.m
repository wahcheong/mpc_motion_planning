function stateNext = simulate_vehicle(state, control, params)
    dt = params.sim.dt;
    L = params.vehicle.L;

    accelalongeration = min(max(control(1), params.mpc.aMin), params.mpc.aMax);
    steeringRateCommand = min(max(control(2), params.mpc.minSteeringRate), params.mpc.maxSteeringRate);

    posX = state(1);
    posY = state(2);
    heading = state(3);
    velocity = state(4);
    steeringAngle = state(5);

    % Forward Euler integration of nonlinear kinematic bicycle model.
    posX = posX + dt * velocity * cos(heading);
    posY = posY + dt * velocity * sin(heading);
    heading = heading + dt * velocity / L * tan(steeringAngle);
    velocity = velocity + dt * accelalongeration;
    steeringAngle = steeringAngle + dt * steeringRateCommand;

    velocity = min(max(velocity, params.vehicle.vMin), params.vehicle.vMax);
    steeringAngle = min(max(steeringAngle, params.vehicle.minSteeringAngle), params.vehicle.maxSteeringAngle);
    heading = wrap_angle_pi(heading);

    stateNext = [posX; posY; heading; velocity; steeringAngle];
end
