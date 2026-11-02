function setup = rover_setup(show_summary, motor_choice, overrides)
% Start here for physical assumptions and controller tuning scales.
% Overrides apply to inputs before derived quantities are calculated.
% The default motor in this function is goBILDA; lab_config explicitly selects Pololu.
%ROVER_SETUP Single source of rover inputs and derived parameters.
% s=rover_setup; s=rover_setup(false,'gobilda');
% s=rover_setup(false,'pololu4752',struct('motor_count',2));
% Edit INPUT values here. Motor specifications belong in motor_*.m.
if nargin<1,show_summary=true;end
if nargin<2, motor_choice='gobilda'; end
if nargin<3,overrides=struct;end


% FILE FLOW: lab_build/digital_lqr_sim -> rover_setup -> motor_pololu4752
% (or motor_gobilda) -> rover_plant and lab_gain. These are ASSUMPTIONS,
% not sensor readings coming from the STM32.
%% INPUT: rover hardware

% Rover physical parameters
setup.total_mass = 7;       % kg, includes rod and payload
setup.m_rod = 0.5;           % kg
setup.m_load = 1.5;          % kg
setup.rod_length = 1;        % m
setup.g = 9.81;
setup.theta_limit_deg = 90;

% Wheels and motors
setup.motor_count = 4;
setup.wheel_diameter = 0.097; % m

% Battery (assuming 3S lithium pack)
setup.battery_voltage = 11.1;    % V nominal
setup.battery_voltage_max = 12.6; % V fully charged

% Motor driver: Cytron MDD20A
setup.driver_model = 'Cytron MDD20A';
setup.driver_channels = 2;
setup.driver_continuous_current_per_channel = 20; % A
setup.driver_peak_current_per_channel = 60;       % A

% Simulation current assumptions
% Manual idealized current cap PER MOTOR, not hardware cutoff
setup.driver_current_limit = NaN;

% Fraction of rated motor stall current used as fallback
setup.current_fraction = 0.25;

% Traction assumptions
setup.tire_friction_coefficient = NaN;
setup.driven_normal_load_fraction = 1;

%% INPUT: simulation and controller
setup.fs=100;
setup.initial_angle_deg=5;
setup.initial_velocity=0;
setup.duration=5;
setup.x_ref=zeros(4,1);
setup.state_scales=[0.20;0.50;5*pi/180;30*pi/180]; %position, horizontal velocity, angle, angle velocity
% This is a tuning scale used in R=1/force_scale^2, NOT a physical force cap.
% Increasing it makes control force cheaper in the LQR optimization.
setup.force_scale=10; % LQR tuning scale [N], NOT a force limit

assert(isstruct(overrides)&&isscalar(overrides),'Overrides must be a scalar struct.');
fields=fieldnames(overrides);
for k=1:numel(fields)
    assert(isfield(setup,fields{k}),'Unknown INPUT field: %s',fields{k});
    setup.(fields{k})=overrides.(fields{k});
end
switch lower(char(motor_choice))
    case 'gobilda',setup.motor=motor_gobilda(false);
    case 'pololu4752',setup.motor=motor_pololu4752(false);
    otherwise,error('Choose gobilda or pololu4752.');
end
setup.motor_choice=char(motor_choice);

%% Validate inputs
positive={'total_mass','rod_length','g','motor_count','wheel_diameter', ...
    'battery_voltage','fs','duration','force_scale','theta_limit_deg'};
for k=1:numel(positive)
    validateattributes(setup.(positive{k}),{'numeric'},{'scalar','real','finite','positive'});
end
validateattributes(setup.motor_count,{'numeric'},{'integer'});
validateattributes(setup.m_rod,{'numeric'},{'scalar','real','finite','nonnegative'});
validateattributes(setup.m_load,{'numeric'},{'scalar','real','finite','nonnegative'});
validateattributes(setup.initial_angle_deg,{'numeric'},{'scalar','real','finite'});
validateattributes(setup.initial_velocity,{'numeric'},{'scalar','real','finite'});
validateattributes(setup.state_scales,{'numeric'},{'size',[4 1],'real','finite','positive'});
validateattributes(setup.x_ref,{'numeric'},{'size',[4 1],'real','finite'});
validateattributes(setup.current_fraction,{'numeric'},{'scalar','real','finite','>',0,'<=',1});
validateattributes(setup.driven_normal_load_fraction,{'numeric'}, ...
    {'scalar','real','finite','>',0,'<=',1});
assert(setup.theta_limit_deg<=90 && abs(setup.initial_angle_deg)<setup.theta_limit_deg, ...
    'Initial angle must be inside the configured stop, at most 90 degrees.');
assert(all(setup.x_ref(2:4)==0),'This version supports stationary upright references.');
validateattributes(setup.driver_current_limit,{'numeric'},{'scalar','real'});
validateattributes(setup.tire_friction_coefficient,{'numeric'},{'scalar','real'});

%% DERIVED: all physical and controller parameters
setup.m=setup.m_rod+setup.m_load;
assert(setup.m>0 && setup.total_mass>setup.m,'Invalid mass budget.');
setup.M=setup.total_mass-setup.m;
setup.rover_mass=setup.M;
% For a uniform rod plus a tip point mass, the rod COM is at half length.
% J sums pivot inertias; Ic uses the parallel-axis theorem; D is the coupled
% mass determinant used by the upright linear model.
setup.L=(setup.m_rod*setup.rod_length/2+setup.m_load*setup.rod_length)/setup.m;
setup.J=(setup.m_rod/3+setup.m_load)*setup.rod_length^2;
setup.Ic=setup.J-setup.m*setup.L^2;
setup.D=setup.total_mass*setup.J-setup.m^2*setup.L^2;
assert(setup.D>0,'Invalid mass determinant.');

setup.wheel_radius=setup.wheel_diameter/2;

%% DERIVED: motor driver calculations

% Number of motors connected to each channel
assert(mod(setup.motor_count,setup.driver_channels)==0, ...
    'Motor count must divide evenly across driver channels.');

setup.motors_per_channel = ...
    setup.motor_count / setup.driver_channels;

% Equal allocation of the continuous current rating
% This is NOT a hardware-enforced per-motor current limit
setup.driver_continuous_allocation_per_motor = ...
    setup.driver_continuous_current_per_channel / ...
    setup.motors_per_channel;

% Estimate stall current at nominal battery voltage
% goBILDA motor stall current is specified at 12 V
setup.stall_current_at_battery = ...
    setup.motor.stall_current * ...
    (setup.battery_voltage / 12);

% Total estimated stall current on each driver channel
setup.stall_current_per_channel = ...
    setup.stall_current_at_battery * ...
    setup.motors_per_channel;

% Estimated stall current with fully charged battery
setup.stall_current_per_channel_max = ...
    setup.motor.stall_current * ...
    (setup.battery_voltage_max / 12) * ...
    setup.motors_per_channel;

setup.theta_limit=setup.theta_limit_deg*pi/180;
setup.Ts=1/setup.fs;
% Bryson-style normalized penalties: smaller allowed state scales mean
% larger Q penalties. force_scale changes optimization cost, not a force cap.
setup.Q=diag(1./setup.state_scales.^2);
setup.R=1/setup.force_scale^2;
% Initial state = [position; velocity; pendulum lean; angular rate].
% Convert the configured starting lean from degrees into radians.
setup.x0=[0;setup.initial_velocity;setup.initial_angle_deg*pi/180;0];
setup.current_limit_provisional=isnan(setup.driver_current_limit);
if setup.current_limit_provisional
    setup.current_limit=setup.current_fraction*setup.motor.stall_current;
else
    validateattributes(setup.driver_current_limit,{'numeric'}, ...
        {'finite','positive','<=',setup.motor.stall_current});
    setup.current_limit=setup.driver_current_limit;
end
% NaN friction means grip has not been specified; infinity disables that
% particular simulated bound. It does not establish unlimited physical traction.
setup.traction_limit=Inf;
if ~isnan(setup.tire_friction_coefficient)
    validateattributes(setup.tire_friction_coefficient,{'numeric'},{'finite','positive'});
    setup.traction_limit=setup.tire_friction_coefficient*setup.total_mass*setup.g ...
        *setup.driven_normal_load_fraction;
end
setup.no_load_ground_speed_rated=setup.motor.omega0*setup.wheel_radius;
setup.theoretical_stall_force=setup.motor_count*setup.motor.stall_torque_Nm/setup.wheel_radius;
setup.total_stall_current=setup.motor_count*setup.motor.stall_current;
% Derived low-speed force uses current AND voltage bounds.
a=setup.motor.evaluate(Inf,0,setup.battery_voltage,setup.current_limit);
setup.estimated_low_speed_force=min(setup.traction_limit, ...
    setup.motor_count*a.torque/setup.wheel_radius);
if show_summary
    fprintf('\n%s | %d motors | %.2f V | %.1f mm wheels\n', ...
        setup.motor.name,setup.motor_count,setup.battery_voltage,setup.wheel_diameter*1000);
    fprintf('Total mass %.2f = chassis %.2f + pendulum %.2f kg\n',setup.total_mass,setup.M,setup.m);
    fprintf('Current cap %.3f A/motor; provisional=%d; low-speed force %.2f N\n', ...
        setup.current_limit,setup.current_limit_provisional,setup.estimated_low_speed_force);
    fprintf('\n--- Motor Driver ---\n');
    fprintf('Driver: %s\n', setup.driver_model);
    fprintf('Channels: %d\n', setup.driver_channels);
    fprintf('Motors per channel: %d\n', setup.motors_per_channel);

    fprintf('Continuous rating: %.1f A/channel\n', ...
        setup.driver_continuous_current_per_channel);

    fprintf('Estimated stall current: %.2f A/channel at %.1f V\n', ...
        setup.stall_current_per_channel, setup.battery_voltage);

    fprintf('Estimated full-charge stall current: %.2f A/channel\n', ...
        setup.stall_current_per_channel_max);
    fprintf('Ideal current loop/braking bus assumed; thermal and grip limits unverified.\n');
end
end

