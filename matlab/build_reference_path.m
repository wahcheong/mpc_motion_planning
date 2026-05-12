function ref = build_reference_path(params)
    x = (0:params.scenario.dxRef:params.scenario.xEnd)';
    y = 0.5 * params.scenario.laneWidth * (1 + tanh(params.scenario.shiftSharpness * (x - params.scenario.xShiftCenter)));

    dy = gradient(y, x);
    ddy = gradient(dy, x);
    heading = atan2(dy, ones(size(dy)));
    % Curvature of y(x) using the exact formula for a planar curve:
    % curvature = y'' / (1 + (y')^2)^(3/2)
    curvature = ddy ./ (1 + dy .^ 2) .^ (3/2);

    refVelocity = params.scenario.vBase - params.scenario.vCurveGain * abs(curvature);
    refVelocity = min(max(refVelocity, params.scenario.vMinCurve), params.vehicle.vMax - 1);

    numPoints = numel(x);

    for idx = 1:numPoints
        ref(idx).x = x(idx);
        ref(idx).y = y(idx);
        ref(idx).psi = heading(idx);
        ref(idx).kappa = curvature(idx);
        ref(idx).v = refVelocity(idx);
    end

end
