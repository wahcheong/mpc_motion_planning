function visualize_results(log, reference_path, params)
    dt = params.sim.dt;
    timeState = 0:dt:params.sim.simDuration;
    timeInput = timeState(1:end - 1);

    refX = reshape([reference_path(1:numel(reference_path)).x], [], 1);
    refY = reshape([reference_path(1:numel(reference_path)).y], [], 1);
    refVelocityAll = reshape([reference_path(1:numel(reference_path)).v], [], 1);

    figure('Name', 'Trajectory');
    plot(refX, refY, '--', 'LineWidth', 2);
    hold on;
    plot(log.state(1, :), log.state(2, :), 'LineWidth', 2);
    grid on;
    axis equal;
    xlabel('x [m]');
    ylabel('y [m]');
    legend('Reference', 'Vehicle', 'Location', 'best');
    title('Autonomous Driving MPC Trajectory Planning');

    figure('Name', 'Tracking and Inputs');
    subplot(3, 1, 1);
    plot(timeInput, log.error(1, :), 'LineWidth', 1.5);
    grid on;
    ylabel('e_y [m]');
    title('Lateral Error');

    subplot(3, 1, 2);
    plot(timeInput, rad2deg(log.error(2, :)), 'LineWidth', 1.5);
    grid on;
    ylabel('e_\psi [deg]');
    title('Heading Error');

    subplot(3, 1, 3);
    plot(timeInput, log.input(1, :), 'LineWidth', 1.5);
    hold on;
    plot(timeInput, rad2deg(log.input(2, :)), 'LineWidth', 1.5);
    grid on;
    xlabel('t [s]');
    ylabel('Control');
    legend('a [m/s^2]', 'delta rate [deg/s]', 'Location', 'best');
    title('MPC Inputs');

    figure('Name', 'Speed and Steering');
    subplot(2, 1, 1);
    refIndices = max(1, min(numel(reference_path), round(interp1(timeInput, log.idxRef, timeState, 'nearest', 'extrap'))));
    refVelocityTrace = refVelocityAll(refIndices);
    plot(timeState, log.state(4, :), 'LineWidth', 1.5);
    hold on;
    plot(timeState, refVelocityTrace, '--', 'LineWidth', 1.2);
    grid on;
    ylabel('v [m/s]');
    legend('Vehicle', 'Reference', 'Location', 'best');
    title('Speed Tracking');

    subplot(2, 1, 2);
    plot(timeState, rad2deg(log.state(5, :)), 'LineWidth', 1.5);
    grid on;
    xlabel('t [s]');
    ylabel('\delta [deg]');
    title('Steering Angle');

    % Quick animation
    figure('Name', 'Animation');
    plot(refX, refY, '--', 'Color', [0.3, 0.3, 0.3], 'LineWidth', 1.5);
    hold on;
    trail = animatedline('Color', [0 0.45 0.74], 'LineWidth', 2);
    vehicleMarker = plot(log.state(1, 1), log.state(2, 1), 'o', 'MarkerSize', 8, ...
        'MarkerFaceColor', [0.85 0.33 0.1], 'MarkerEdgeColor', 'k');
    grid on;
    axis equal;
    xlabel('x [m]');
    ylabel('y [m]');
    title('Vehicle Motion');

    for k = 1:5:numel(timeState)
        addpoints(trail, log.state(1, k), log.state(2, k));
        set(vehicleMarker, 'XData', log.state(1, k), 'YData', log.state(2, k));
        drawnow limitrate;
    end

    fprintf('\nSimulation metrics:\n');
    fprintf('RMS lateral error: %.3f m\n', rms(log.error(1, :)));
    fprintf('Max |lateral error|: %.3f m\n', max(abs(log.error(1, :))));
    fprintf('RMS heading error: %.3f deg\n', rms(rad2deg(log.error(2, :))));
    fprintf('Fallback solver use: %d / %d steps\n', nnz(log.isFallbackUsed), numel(log.isFallbackUsed));
end
