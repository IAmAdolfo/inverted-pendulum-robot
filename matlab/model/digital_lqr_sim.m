function result = digital_lqr_sim(make_plots, fs, initial_angle_deg, setup, options)
% Each controller sample reads state, computes force, and converts it to a
% held CURRENT target. ode45 evolves the nonlinear mechanics between samples.
% For direct PWM drive, compare with review/.../matlab/simulate_voltage_hold.m.
%DIGITAL_LQR_SIM Sampled outer LQR driving the configured nonlinear plant.
% digital_lqr_sim;                       % setup defaults (goBILDA)
% s=rover_setup(false,'gobilda');
% r=digital_lqr_sim(true,100,10,s);
% Pass [] for fs/angle to use setup defaults.
% No Control System Toolbox required. Continuous K is sampled (NOT dlqr).
% Ideal fast current regulation is assumed inside the driver. Current
% TARGET is held per sample; force can change continuously with speed.
% Optional synthetic state noise/delay; no motor inductance, heating, backlash or wheel inertia.
% One simulated feedback loop: measure x -> compute F=-K*(x-x_ref)
% -> convert F to a motor current target -> integrate nonlinear motion
% until the next sample -> repeat and log the results.
% This runs in MATLAB, not on the physical STM32 board.
if nargin<5,options=struct;end
if ~isfield(options,'K'),options.K=[];end
if ~isfield(options,'delay_samples'),options.delay_samples=0;end
if ~isfield(options,'noise_std'),options.noise_std=zeros(4,1);end
if ~isfield(options,'initial_angular_rate'),options.initial_angular_rate=0;end
validateattributes(options.delay_samples,{'numeric'},{'scalar','integer','nonnegative'});
validateattributes(options.noise_std,{'numeric'},{'size',[4 1],'finite','nonnegative'});
if nargin<1,make_plots=true;end
if nargin<4,setup=rover_setup(false);end
% Rebuild through setup so overrides cannot leave derived parameters stale.
override=struct;
if nargin>=2 && ~isempty(fs),override.fs=fs;end
if nargin>=3 && ~isempty(initial_angle_deg),override.initial_angle_deg=initial_angle_deg;end
% Copy only documented INPUT fields from setup into the rebuilding call.
inputs={'total_mass','m_rod','m_load','rod_length','g','theta_limit_deg', ...
    'motor_count','wheel_diameter','battery_voltage','driver_current_limit', ...
    'current_fraction','tire_friction_coefficient','driven_normal_load_fraction', ...
    'battery_voltage_max','driver_model','driver_channels', ...
    'driver_continuous_current_per_channel','driver_peak_current_per_channel', ...
    'fs','initial_angle_deg','initial_velocity','duration','x_ref','state_scales','force_scale'};
for j=1:numel(inputs)
    if ~isfield(override,inputs{j}),override.(inputs{j})=setup.(inputs{j});end
end
s=rover_setup(false,setup.motor_choice,override);
plant=rover_plant(s); A=plant.A;B=plant.B;Q=s.Q;R=s.R;
% Solve the continuous-time force-input LQR design. Sampling this K later
% does not turn it into a discrete-time LQR optimization.
H=[A -B*(R\B');-Q -A'];
[W,E]=eig(H);stable=real(diag(E))<0;
assert(nnz(stable)==4,'Cannot identify LQR stable subspace.');
W=W(:,stable);P=real(W(5:8,:)/W(1:4,:));P=(P+P')/2;
K=R\(B'*P);
residual=A'*P+P*A-P*B*(R\B')*P+Q;
assert(norm(residual,'fro')<1e-6*max(1,norm(Q,'fro')),'Large Riccati residual.');
assert(all(real(eig(A-B*K))<0),'Ideal continuous loop unstable.');

if ~isempty(options.K)
    validateattributes(options.K,{'numeric'},{'size',[1 4],'finite','real'});
    K=options.K;
end
% Local current-hold linearization about upright REST. Force-to-current
% conversion compensates viscous loss using sampled velocity; between
% samples the viscous loss acts on the continuously changing velocity.
drag=s.motor_count*s.motor.b/s.wheel_radius^2;
Ahold=A-B*[0 drag 0 0];
% The augmented matrix exponential gives exact local zero-order-hold
% linear dynamics. Pole magnitude below one is a local unsaturated diagnostic.
T=expm([Ahold B;zeros(1,5)]*s.Ts);
Ad=T(1:4,1:4);Bd=T(1:4,5);
sampled_poles=eig(Ad+Bd*([0 drag 0 0]-K));
if any(abs(sampled_poles)>=1)
    warning('Rover:Sampling','Unsaturated current-hold linearization is unstable.');
end
opts=odeset('RelTol',1e-7,'AbsTol',1e-9, ...
    'MaxStep',min(0.01,s.Ts),'Events',plant.fall_event);
clock=(0:s.Ts:s.duration)';
if clock(end)<s.duration,clock(end+1)=s.duration;end
tc=cell(numel(clock)-1,1);xc=tc;dc=tc;
x=s.x0;x(4)=options.initial_angular_rate;
s.x0=x;fell=false;fall_time=NaN;
measurements=repmat(x,1,options.delay_samples+1);
% Controller instants and ODE integration steps are different: feedback is
% updated once here, while the plant advances through the whole sample interval.
for k=1:numel(clock)-1
% Shift the synthetic measurement history, then use its oldest column.
% This models an integer sample delay and independent state noise, not an IMU.
    measurements=[measurements(:,2:end),x+options.noise_std.*randn(4,1)];
    measured=measurements(:,1);
    % Sum weighted errors in position, speed, lean and lean rate.
% This result is total REQUESTED horizontal force [N], not PWM duty.
requested=-K*(measured-s.x_ref);
    % Convert force into a desired current per motor, then let the actuator
% enforce modeled limits. This sim assumes an ideal current regulator;
% a basic PWM motor driver does not itself provide that regulator.
command=plant.current_for_force(requested,measured(2));
    [tt,xx,te,xe]=ode45(@(~,z) plant.driven_dynamics(z,command), ...
        [clock(k) clock(k+1)],x,opts);
    if ~isempty(te)
        mask=tt<te(1);tt=[tt(mask);te(1)];xx=[xx(mask,:);xe(1,:)];
        fell=true;fall_time=te(1);
    end
% Log the held request alongside actual constrained actuator behavior
% at every ODE output time, rather than assuming requested equals applied.
    dd=zeros(numel(tt),7);
    for j=1:numel(tt)
        a=plant.actuator(command,xx(j,2));
        dd(j,:)=[requested a.force a.current a.voltage a.force_min a.force_max command];
    end
    tc{k}=tt;xc{k}=xx;dc{k}=dd;x=xx(end,:)';
    if fell,break;end
end
% Duplicate boundary timestamps preserve the left/right command values.
t=vertcat(tc{1:k});X=vertcat(xc{1:k});d=vertcat(dc{1:k});
result.options=options;result.t=t;result.X=X;result.K=K;result.Q=Q;result.R=R;result.P=P;
result.setup=s;result.parameters=s;result.fs=s.fs;result.Ts=s.Ts;
result.fell=fell;result.fall_time=fall_time;
result.sampled_poles=sampled_poles;result.closed_loop_poles=eig(A-B*K);
result.F_requested=d(:,1);result.F_applied=d(:,2);
result.current_A_per_motor=d(:,3);result.voltage_V_per_motor=d(:,4);
result.F_min=d(:,5);result.F_max=d(:,6);result.current_command_A=d(:,7);
result.peak_speed=max(abs(X(:,2)));
result.peak_displacement=max(abs(X(:,1)-s.x_ref(1)));
result.status='completed; inspect settling and travel criteria';
if fell,result.status='failed: reached angle stop';end
if make_plots
fprintf('%s | peak speed %.3f m/s | final angle %.4f deg\n', ...
    result.status,result.peak_speed,X(end,3)*180/pi);
fprintf('Peak requested/applied force %.2f / %.2f N; current %.3f A/motor\n', ...
    max(abs(d(:,1))),max(abs(d(:,2))),max(abs(d(:,3))));
end
if make_plots
    figure('Name',[s.motor.name ' sampled LQR']);
    values=X;values(:,3:4)=values(:,3:4)*180/pi;
    labels={'Position [m]','Velocity [m/s]','Angle [deg]','Angular rate [deg/s]'};
    for j=1:4
        subplot(4,2,j);plot(t,values(:,j));grid on;
        xlabel('Time [s]');ylabel(labels{j});
    end
    subplot(4,2,[5 6]);
    plot(t,d(:,1),'--',t,d(:,2),'-',t,d(:,5),':',t,d(:,6),':');grid on;
    xlabel('Time [s]');ylabel('Force [N]');
    legend('Requested','Applied','Lower feasible','Upper feasible');
    subplot(4,2,7);plot(t,d(:,3));grid on;
    xlabel('Time [s]');ylabel('Current per motor [A]');
    subplot(4,2,8);plot(t,d(:,4));grid on;
    xlabel('Time [s]');ylabel('Average terminal voltage [V]');
    sgtitle(sprintf('%s | %g Hz | %g-degree lean',s.motor.name,s.fs,s.initial_angle_deg));
end
end

