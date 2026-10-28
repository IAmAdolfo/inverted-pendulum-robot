function result=simulate_voltage_hold(s,K,c)
% Model of PWM feedforward: compute voltage once per controller tick and hold it.
% Current changes between ticks as back EMF changes with wheel speed.
% State order and SI units match rover_control.h; both sides are assumed equal.
% Reuses original nonlinear MECHANICS but holds voltage rather than current.
% Straight travel, equal side speeds, ideal averaged PWM/braking bus.
% No inductance, slip, gearbox backlash, IMU dynamics, quantization or deadtime.
p=rover_plant(s); x=s.x0; n=sum(c.motors); r=c.radius_m;
drag=n/r^2*(c.kt_Nm_A*c.ke_V_s_rad/c.resistance_ohm+c.viscous_Nm_s_rad);
% Holding voltage introduces electrical damping through back EMF in addition
% to viscous loss. This local model diagnoses small-signal sampled stability.
Av=p.A-p.B*[0 drag 0 0]; Bv=p.B*n*c.kt_Nm_A/(r*c.resistance_ohm);
T=expm([Av Bv;zeros(1,5)]*c.sample_s);
Kv=-c.resistance_ohm*r/(n*c.kt_Nm_A)*K+ ...
    [0 (c.resistance_ohm*c.viscous_Nm_s_rad/c.kt_Nm_A+c.ke_V_s_rad)/r 0 0];
result.sampled_voltage_poles=eig(T(1:4,1:4)+T(1:4,5)*Kv);
result.local_stable=all(abs(result.sampled_voltage_poles)<1);
result.fell=false; result.failure=''; result.t=[]; result.x=[]; result.log=[];
opts=odeset('RelTol',1e-8,'AbsTol',1e-10,'MaxStep',c.sample_s/10,'Events',@stop_tilt);
for t=0:c.sample_s:s.duration-c.sample_s
    F=-K*(x-s.x_ref);
    try
        a=force_to_pwm(c,F,[x(2)/r x(2)/r],s.battery_voltage);
    catch err
        result.failure=err.message; break;
    end
    V=a.voltage_V(1);
    [tt,xx,te]=ode45(@(~,z) rhs(z,V),[t min(t+c.sample_s,s.duration)],x,opts);
% Recompute current along the entire held-voltage trajectory; it is not clamped
% inside the ODE. Report between-sample current excursions instead of hiding them.
    I=(V-c.ke_V_s_rad*xx(:,2)/r)/c.resistance_ohm;
    actualF=n*(c.kt_Nm_A*I-c.viscous_Nm_s_rad*xx(:,2)/r)/r;
    result.t=[result.t;tt]; result.x=[result.x;xx]; %#ok<AGROW>
    result.log=[result.log;repmat([F a.limited_force_N V a.duty(1)],numel(tt),1) I actualF]; %#ok<AGROW>
    x=xx(end,:)';
    if ~isempty(te),result.fell=true;break;end
end
result.columns={'requested_force_N','limited_force_N','voltage_V','duty','modeled_current_A','modeled_force_N'};
result.final_state=x;
if isempty(result.log)
    result.peak_current_A=NaN;result.current_bound_exceeded=true;
else
    result.peak_current_A=max(abs(result.log(:,5)));
    result.current_bound_exceeded=result.peak_current_A>c.model_current_limit_A+1e-6;
end
% Limit is checked at command instants only. A held voltage can exceed the
% predicted current bound between samples; report it, do NOT clamp it away.
    function dz=rhs(z,V)
        w=z(2)/r; I=(V-c.ke_V_s_rad*w)/c.resistance_ohm;
        force=n*(c.kt_Nm_A*I-c.viscous_Nm_s_rad*w)/r;
        dz=p.dynamics(z,force);
    end
    function [value,isterminal,direction]=stop_tilt(~,z)
        value=c.max_angle_rad-abs(z(3));isterminal=1;direction=-1;
    end
end
