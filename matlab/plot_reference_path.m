clear;
clc;
close all;

% Load parameters and generate reference path
params = create_scenario();
ref = build_reference_path(params);

% Extract x and y coordinates
refX = [ref.x];
refY = [ref.y];

% Plot the reference path
figure('Name', 'Reference Path');
plot(refX, refY, 'b-', 'LineWidth', 2);
grid on;
axis equal;
xlabel('x [m]');
ylabel('y [m]');
title('Generated Reference Path');
legend('Reference Trajectory');

% Optional: Add markers at key points
hold on;
plot(refX(1), refY(1), 'go', 'MarkerSize', 10, 'LineWidth', 2); % Start
plot(refX(end), refY(end), 'ro', 'MarkerSize', 10, 'LineWidth', 2); % End
legend('Reference Trajectory', 'Start', 'End');
