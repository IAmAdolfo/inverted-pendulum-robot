function result = continuous_lqr_sim(make_plots, initial_angle_deg)
% Historical force-limited continuous-feedback experiment, outside the active lab.
% It expects plant.parameters.F_max; the current plant/setup do not define that
% field, so this legacy entry point is not directly runnable with them.
% Keep it as a reference; use START_HERE or the review voltage-hold simulation.
%CONTINUOUS_LQR_SIM Original saturated LQR with continuous state feedback.
%   continuous = continuous_lqr_sim;        % Simulate and plot
%   continuous = continuous_lqr_sim(false); % Simulate without figures
% Put all three .m files in the same MATLAB Current Folder or on the path.
% Requires base MATLAB R2018b or newer (sgtitle); no additional toolbox.
% Function scope replaces clear/clc/close all so comparisons stay available.
if nargin < 1, make_plots = true; end
if nargin < 2, initial_angle_deg = 5; end
validateattributes(initial_angle_deg, {'numeric'}, ...
    {'scalar','real','finite','>',-90,'<',90});
% Example: continuous_lqr_sim(true,11). Start strictly inside the stops.

%% Shared plant: all physics and physical parameters live in rover_plant.m
plant = rover_plant();
A = plant.A;
B = plant.B;
F_max = plant.parameters.F_max;

%% Initial condition: stopped rover, specified lean (default 5 degrees)
x0 = [0; 0; initial_angle_deg*pi/180; 0];
%% Balance at the starting position
x_ref = [0; 0; 0; 0];

%% LQR weighting scales -- initial tuning choices
% Here we say what we consider a meaningful amount of deviation.
% These tuning choices are repeated in the two simulations for readability.
% Keep them identical when comparing continuous and sampled control.
position_scale = 0.20;             % [m]
velocity_scale = 0.50;             % [m/s]
angle_scale = 5*pi/180;            % [rad]
angular_velocity_scale = 30*pi/180; % [rad/s]
force_scale = 10;                  % [N], weighting scale, not a limit

%% State and force penalties
Q = diag([1/position_scale^2, 1/velocity_scale^2, ...
          1/angle_scale^2, 1/angular_velocity_scale^2]);
R = 1/force_scale^2;

%% Calculate continuous-time LQR gains without Control System Toolbox
n = size(A, 1);
% Matrix used to solve the LQR Riccati equation
H = [A, -B*(R\B'); -Q, -A'];
[V, E] = eig(H);
% Select eigenvectors associated with negative-real-part eigenvalues
stable = real(diag(E)) < 0;
if nnz(stable) ~= n
    error('Could not identify the required stable subspace.');
end
Vs = V(:, stable);
% Recover the Riccati solution and controller gains
P = real(Vs(n+1:end, :) / Vs(1:n, :));
P = (P + P')/2;
K = R \ (B' * P);

%% Check the ideal linear closed-loop system
closed_loop_poles = eig(A - B*K);
assert(all(real(closed_loop_poles) < 0), 'Linear closed loop is unstable.');
disp('A matrix:'); disp(A);
disp('B matrix:'); disp(B);
disp('LQR gains [position, velocity, angle, angular velocity]:'); disp(K);
disp('Continuous-time closed-loop poles:'); disp(closed_loop_poles);
%% Force requested at the initial lean
F_initial = -K*(x0 - x_ref);
fprintf('Initial requested force [N]: %.6f\n', F_initial);

T_end = 30;                         % Simulation duration [s]
options = odeset('RelTol', 1e-7, 'AbsTol', 1e-9, ...
    'Events', plant.fall_event, 'MaxStep', 0.01);

%% Simulate balance in place
tspan = 0:0.01:T_end;              % Saved output times [s]
% Saved times do NOT define controller updates. ode45 recomputes feedback
% at every internal evaluation, approximating continuous-time control.
[t, X, te, xe] = ode45(@(~,x) plant.dynamics(x, ...
    max(-F_max, min(F_max, -K*(x - x_ref)))), tspan, x0, options);
fell = ~isempty(te);
fall_time = NaN;
impact_state_before = [];
if fell
    fall_time = te(1);
    impact_state_before = xe(1,:);
    impact_state_before(3) = sign(impact_state_before(3))*plant.parameters.theta_limit;
    keep = t < fall_time;
    t = [t(keep); fall_time];
    X = [X(keep,:); impact_state_before];
end

%% Calculate requested and applied forces at saved times
F_requested = -(X - x_ref.') * K.';
F_applied = max(-F_max, min(F_max, F_requested));
% Terminal force is the pre-contact value, not a new post-impact command.
if fell, X(end,4) = 0; end
plot_title = sprintf('Continuous LQR -- initial %g-degree lean', initial_angle_deg);

% Each column of X is one state:
% X(:,1) = position; X(:,2) = velocity;
% X(:,3) = pendulum angle; X(:,4) = pendulum angular velocity.

%% Measure balance performance
% Peaks are measured at saved times; they are not exact intersample extrema.
peak_displacement = max(abs(X(:,1) - x_ref(1)));
peak_speed = max(abs(X(:,2)));
peak_requested_force = max(abs(F_requested));
fprintf('\n--- Balance test: %.1f degree initial lean ---\n', x0(3)*180/pi);
fprintf('Maximum distance from target: %.3f m\n', peak_displacement);
fprintf('Maximum rover speed: %.3f m/s\n', peak_speed);
fprintf('Maximum requested force: %.2f N\n', peak_requested_force);
fprintf('Final pendulum angle: %.3f deg\n', X(end,3)*180/pi);
fprintf('Final position error: %.4f m\n', X(end,1) - x_ref(1));

%% Return results for comparison and capstone documentation
result.fell = fell;
result.fall_time = fall_time;
result.impact_state_before = impact_state_before;
% X ends with the assumed stopped angular velocity; keep pre-contact
% velocity separately. No rebound, contact forces, or later motion modeled.
if fell
    result.status = 'failed: angle limit reached';
    fprintf('FAILED: reached the angle stop at %.6f s.\n', fall_time);
    plot_title = sprintf('%s -- FALL at %.3f s', plot_title, fall_time);
else
    result.status = 'completed without reaching angle limit';
end
% Completing a run alone is not proof of meeting recovery/settling criteria.
result.t = t;
result.X = X;
result.F_requested = F_requested;
result.F_applied = F_applied;
result.K = K;
result.Q = Q;
result.R = R;
result.P = P;
result.x0 = x0;
result.x_ref = x_ref;
result.parameters = plant.parameters;
result.closed_loop_poles = closed_loop_poles;
result.peak_displacement = peak_displacement;
result.peak_speed = peak_speed;
result.peak_requested_force = peak_requested_force;

%% Plot the four states
if make_plots
    figure('Name', plot_title);
    labels = {'Position [m]', 'Velocity [m/s]', ...
              'Pendulum angle [deg]', 'Angular velocity [deg/s]'};
    % Convert angles to degrees for display only
    plot_values = X;
    plot_times = t;
    if fell
        % Draw the instantaneous omega reset vertically at the stop time.
        plot_values = [X(1:end-1,:); impact_state_before; X(end,:)];
        plot_times = [t; t(end)];
    end
    plot_values(:,3:4) = plot_values(:,3:4)*180/pi;
    for i = 1:4
        subplot(3,2,i);
        plot(plot_times, plot_values(:,i), 'LineWidth', 1.5);
        xlabel('Time [s]'); ylabel(labels{i}); grid on;
    end
    %% Plot motor force
    subplot(3,2,[5 6]);
    plot(t, F_requested, '--', t, F_applied, '-', 'LineWidth', 1.5);
    xlabel('Time [s]'); ylabel('Force [N]');
    legend('Requested', 'Applied'); grid on;
    sgtitle(plot_title);
end
end
