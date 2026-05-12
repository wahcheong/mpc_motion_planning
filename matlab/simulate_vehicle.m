function stateNext = simulate_vehicle(state, control, params)
    Ts = params.sim.Ts;
    L = params.vehicle.L;

    accelalongeration = min(max(control(1), params.mpc.aMin), params.mpc.aMax);
    steeringRateCommand = min(max(control(2), params.mpc.deltaRateMin), params.mpc.deltaRateMax);

    posX = state(1);
    posY = state(2);
    heading = state(3);
    velocity = state(4);
    steeringAngle = state(5);

    % Forward Euler integration of nonlinear kinematic bicycle model.
    posX = posX + Ts * velocity * cos(heading);
    posY = posY + Ts * velocity * sin(heading);
    heading = heading + Ts * velocity / L * tan(steeringAngle);
    velocity = velocity + Ts * accelalongeration;
    steeringAngle = steeringAngle + Ts * steeringRateCommand;

    velocity = min(max(velocity, params.vehicle.vMin), params.vehicle.vMax);
    steeringAngle = min(max(steeringAngle, params.vehicle.deltaMin), params.vehicle.deltaMax);
    heading = wrap_angle_pi(heading);

    stateNext = [posX; posY; heading; velocity; steeringAngle];
end
