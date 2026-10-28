% Self-contained early example with a 0.9144 m rod and an assumed 18 N force cap.
% Unlike the active motor model, it directly clips force without voltage/current
% conversion. Running this script clears the MATLAB workspace and closes figures.
%% Initial setup
clear;
clc;
close all;

%% Assumed parameters — replace with actual hardware values later
M = 5.0;            % Rover mass [kg]
m_rod = 0.5;        % Uniform rod mass [kg]
m_load = 1.5;       % Point load at rod tip [kg]
rod_length = 0.9144; % Pivot-to-tip length [m] -- (3ft)
g = 9.81;           % Gravity [m/s^2]

%% Combined pendulum properties
m = m_rod + m_load;

% Pivot to combined center of mass
L = (m_rod*rod_length/2 + m_load*rod_length)/m;

% Moment of inertia about pivot
J = (1/3)*m_rod*rod_length^2 + m_load*rod_length^2;

% Moment of inertia about combined center of mass
Ic = J - m*L^2;

D = (M + m)*J - m^2*L^2;

%% Linearized model
% State order: x = [position; velocity; angle; angular velocity]

A = [0, 1, 0, 0;
     0, 0, -m^2*g*L^2/D, 0;
     0, 0, 0, 1;
     0, 0, (M + m)*m*g*L/D, 0];

B = [0;
     J/D;
     0;
     -m*L/D];

%% Initial condition: stopped rover, pendulum leaning 5 degrees
x0 = [0;
      0;
      5*pi/180;
      0];

%% Balance at the starting position
x_ref = [0;
        0;
        0;
        0];

disp('A matrix:');
disp(A);

disp('B matrix:');
disp(B);

%% LQR weighting scales — initial tuning choices
%%Here we say what we consider a meaningful amount of deviation
position_scale = 0.20;          % [m]
velocity_scale = 0.50;          % [m/s]
angle_scale = 5*pi/180;         % [rad] 
angular_velocity_scale = 30*pi/180; % [rad/s]
force_scale = 10;              % [N], weighting scale, not a limit

%% State and force penalties
Q = diag([1/position_scale^2, ...
          1/velocity_scale^2, ...
          1/angle_scale^2, ...
          1/angular_velocity_scale^2]);

R = 1/force_scale^2;

%% Calculate continuous-time LQR gains without Control System Toolbox
n = size(A, 1);

% Matrix used to solve the LQR Riccati equation
H = [A,    -B*(R\B');
     -Q,   -A'];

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

disp('LQR gains [position, velocity, angle, angular velocity]:');
disp(K);

%% Check the ideal linear closed-loop system
closed_loop_poles = eig(A - B*K);

disp('Closed-loop poles:');
disp(closed_loop_poles);

%% Force requested at our initial 5-degree lean
F_initial = -K*(x0 - x_ref);

disp('Initial requested force [N]:');
disp(F_initial);

%% Simulate balance in place
F_max = 18;             % Assumed available force limit [N]
tspan = 0:0.01:30;      % Saved output times [s]

options = odeset('RelTol', 1e-7, 'AbsTol', 1e-9);

[t, X] = ode45(@(t,x) rover_dynamics( ...
    x, K, x_ref, M, m, L, J, g, F_max), ...
    tspan, x0, options);

% Each column of X is one state:
% X(:,1) = position
% X(:,2) = velocity
% X(:,3) = pendulum angle
% X(:,4) = pendulum angular velocity

%% Calculate requested and applied forces at saved times
F_requested = -(X - x_ref.') * K.';
F_applied = max(-F_max, min(F_max, F_requested));

%% Measure balance performance
peak_displacement = max(abs(X(:,1) - x_ref(1)));
peak_speed = max(abs(X(:,2)));
peak_requested_force = max(abs(F_requested));

fprintf('\n--- Balance test: %.1f degree initial lean ---\n', ...
    x0(3)*180/pi);

fprintf('Maximum distance from target: %.3f m\n', ...
    peak_displacement);

fprintf('Maximum rover speed: %.3f m/s\n', ...
    peak_speed);

fprintf('Maximum requested force: %.2f N\n', ...
    peak_requested_force);

fprintf('Final pendulum angle: %.3f deg\n', ...
    X(end,3)*180/pi);

fprintf('Final position error: %.4f m\n', ...
    X(end,1) - x_ref(1));

%% Plot the four states
figure;

labels = {'Position [m]', ...
          'Velocity [m/s]', ...
          'Pendulum angle [deg]', ...
          'Angular velocity [deg/s]'};

% Convert angles to degrees for display only
plot_values = X;
plot_values(:,3:4) = X(:,3:4)*180/pi;

for i = 1:4
    subplot(3,2,i);
    plot(t, plot_values(:,i), 'LineWidth', 1.5);
    xlabel('Time [s]');
    ylabel(labels{i});
    grid on;
end

%% Plot motor force
subplot(3,2,[5 6]);
plot(t, F_requested, '--', t, F_applied, '-', ...
    'LineWidth', 1.5);
xlabel('Time [s]');
ylabel('Force [N]');
legend('Requested', 'Applied');
grid on;

sgtitle('Balance in place — initial 5-degree lean');

%% Keep this function at the bottom of the file
function dx = rover_dynamics(x, K, x_ref, M, m, L, J, g, F_max)

    velocity = x(2);
    theta = x(3);
    omega = x(4);

    % Controller chooses the force
    F = -K*(x - x_ref);

    % Apply the assumed motor-force limit
    F = max(-F_max, min(F_max, F));

    % Physical model calculates the resulting accelerations
    denominator = J*(M + m) - m^2*L^2*cos(theta)^2;

    p_ddot = (J*F ...
        + J*m*L*omega^2*sin(theta) ...
        - m^2*g*L^2*sin(theta)*cos(theta)) / denominator;

    theta_ddot = (m*g*L*sin(theta) ...
        - m*L*p_ddot*cos(theta)) / J;

    dx = [velocity;
          p_ddot;
          omega;
          theta_ddot];
end