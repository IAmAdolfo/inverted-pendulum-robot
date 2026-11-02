function plant = rover_plant(setup)
% Maps a total horizontal force [N] to the four state derivatives.
% M is chassis mass, m pendulum mass, L pivot-to-COM distance, and J pivot inertia.
% Positive angle leans toward positive rover travel; upright is theta = 0.
%ROVER_PLANT Mechanics and actuator integration; no editable hardware values.
% plant=rover_plant(rover_setup(false,'gobilda'));
% plant.dynamics(x,F) retains the original FORCE-input mechanical interface.
% plant.driven_dynamics(x,Icmd) adds the motor's actual force at current speed.
if nargin<1,setup=rover_setup(false);end
p=setup;
plant.parameters=p;
% Linearization around upright rest. A contains free/gravity dynamics;
% B describes how one newton changes rover and angular acceleration.
% With x=[p;v;theta;omega], x_dot=A*x+B*F approximates motion near upright.
% LQR design uses this linear form; the simulation below retains sin/cos
% and integrates the NONLINEAR model between controller samples.
plant.A=[0 1 0 0;0 0 -p.m^2*p.g*p.L^2/p.D 0;0 0 0 1; ...
    0 0 (p.M+p.m)*p.m*p.g*p.L/p.D 0];
plant.B=[0;p.J/p.D;0;-p.m*p.L/p.D];
plant.dynamics=@(x,F) dynamics(x,F,p);
plant.actuator=@(command,v) actuator(command,v,p);
plant.current_for_force=@(F,v) p.motor.current_for_torque( ...
    F*p.wheel_radius/p.motor_count,v/p.wheel_radius);
plant.driven_dynamics=@(x,command) driven(x,command,p);
plant.fall_event=@(t,x) fall_event(t,x,p.theta_limit);
end

function out=actuator(command,v,p)
w=v/p.wheel_radius;
% Finite traction setting models an ideal no-slip torque allocator.
% Unknown coefficient -> unlimited grip; no actual wheel-slip dynamics.
a=p.motor.evaluate(command,w,p.battery_voltage,p.current_limit);
% Total wheel force is motor count times output torque divided by radius.
% The traction bound here is an ideal allocation limit, not a wheel-slip model.
scale=p.motor_count/p.wheel_radius;
lo=max(-p.traction_limit,scale*a.torque_min);
hi=min( p.traction_limit,scale*a.torque_max);
if lo>hi,error('Rover:Traction','No feasible no-slip force; add slip dynamics.');end
F=min(hi,max(lo,scale*a.torque));
a=p.motor.evaluate(p.motor.current_for_torque(F/scale,w),w, ...
    p.battery_voltage,p.current_limit);
out=a;out.force=scale*a.torque;out.force_min=lo;out.force_max=hi;
end

function dx=driven(x,command,p)
a=actuator(command,x(2),p);
dx=dynamics(x,a.force,p);
end

% Nonlinear equations of motion: horizontal force -> rover acceleration
% and pendulum angular acceleration. ode45 uses the returned derivative
% dx=[velocity; acceleration; angular rate; angular acceleration].
function dx=dynamics(x,F,p)
theta=x(3);omega=x(4);
% Solve the coupled horizontal and angular equations with full sin/cos terms.
% The omega-squared term accounts for pendulum motion; do not replace this
% nonlinear denominator with the constant linearization determinant.
den=p.J*(p.M+p.m)-p.m^2*p.L^2*cos(theta)^2;
accel=(p.J*F+p.J*p.m*p.L*omega^2*sin(theta) ...
    -p.m^2*p.g*p.L^2*sin(theta)*cos(theta))/den;
alpha=(p.m*p.g*p.L*sin(theta)-p.m*p.L*accel*cos(theta))/p.J;
dx=[x(2);accel;omega;alpha];
end

function [value,isterminal,direction]=fall_event(~,x,limit)
% Each event approaches zero from above at one angular stop; terminating
% the integration avoids treating post-fall motion as successful balancing.
value=[limit-x(3);limit+x(3)];
isterminal=[1;1];direction=[-1;-1];
end

