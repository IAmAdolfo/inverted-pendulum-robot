function c=lab_config(preset)
% Defines the experiment inputs, sweep axes, and example acceptance criteria.
% A fixed gain tests one controller across conditions; redesign retunes for each case.
% Changing these requirements changes what pass means, not the simulated mechanics.
%LAB_CONFIG Editable experiment specification. SI units unless named otherwise.
% Presets are exploratory ranges, NOT approved hardware operating limits.
if nargin==0,preset='smoke';end
% The returned struct c is the experiment recipe passed to lab_run(c).
% "motor" chooses Pololu, "base" supplies rover settings, and "axes"
% below determines which parameter combinations the lab will simulate.
c.schema_version=1;c.name=char(preset);c.motor='pololu4752';
c.base=struct('wheel_diameter',0.097,'battery_voltage',11.1, ...
    'duration',8,'initial_angle_deg',5);
c.criteria=struct('state_tolerance',[0.02;0.03;0.5*pi/180;2*pi/180], ...
    'hold_s',1,'max_settling_s',6,'max_travel_m',1.5, ...
    'max_speed_mps',Inf,'max_current_A',Inf);
c.criteria_note='EXAMPLE acceptance criteria: replace with team requirements; Inf means not assessed.';
c.gain_policy='fixed'; % fixed nominal K for robustness; redesign for tuning/hardware
c.axes=struct;c.seed=2700;c.max_runs=500;c.save_traces=true;
c.output_root=fullfile(fileparts(mfilename('fullpath')),'results');
% A preset does not run anything; it only specifies a collection of tests.
% Example: c=lab_config('angle'); [T,folder]=lab_run(c);
% To test additional tilt angles, edit c.axes.initial_angle_deg.
switch char(preset)
 case 'smoke'
  c.axes.initial_angle_deg=[1 5];
 case 'angle'
  c.axes.initial_angle_deg=[-15 -14 -12 -10 -5 0 5 10 12 14 15];
 case 'wheel'
  c.gain_policy='redesign';
  c.axes.wheel_diameter=[0.06 0.075 0.085 0.097 0.11];
  c.axes.initial_angle_deg=[5 10 12 14 15];
 case 'tuning'
  c.gain_policy='redesign';
  c.axes.q_angle_multiplier=[0.25 1 4];
  c.axes.r_multiplier=[0.25 1 4];
  c.axes.q_position_multiplier=[0.5 1 2];
  c.axes.initial_angle_deg=[5 10 14];
 case 'battery'
  c.axes.battery_voltage=[10.5 11.1 12.6];
  c.axes.initial_angle_deg=[5 10 14];
 case 'payload'
  c.axes.payload_kg=[1 1.5 2]; % chassis and rod masses held fixed
  c.axes.initial_angle_deg=[5 10 14];
 case 'geometry'
  c.axes.rod_length=[0.85 1 1.15]; % moves tip load and rod COM consistently
  c.axes.initial_angle_deg=[5 10 14];
 case 'traction'
  c.axes.tire_friction_coefficient=[0.4 0.7 1];
  c.axes.initial_angle_deg=[5 10 14];
 case 'current'
  c.axes.current_fraction=[0.15 0.20 0.25];
  c.axes.initial_angle_deg=[5 10 14];
 case 'timing'
  c.axes.fs=[50 100 200];c.axes.delay_s=[0 0.01 0.03];
  c.axes.initial_angle_deg=[5 10 14];
 case 'noise'
  c.axes.noise_multiplier=[0 1 2];c.axes.repeat=[1 2 3];
  c.axes.initial_angle_deg=[5 10];
 case 'initial_state'
  c.axes.initial_velocity=[-0.3 0 0.3];
  c.axes.initial_rate_deg_s=[-10 0 10];
  c.axes.initial_angle_deg=[-10 5 10];
 case 'validation'
  c.axes.battery_voltage=[10.5 12.6];c.axes.payload_kg=[1 2];
  c.axes.tire_friction_coefficient=[0.5 0.8];
  c.axes.delay_s=[0 0.02];c.axes.initial_angle_deg=[-10 10];
 otherwise,error('Lab:Preset','Unknown preset %s.',preset);
end
end
