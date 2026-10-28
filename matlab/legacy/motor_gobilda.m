function motor = motor_gobilda(run_test)
% Historical copy; active experiments use the matching file under model/.
% Fits a steady-state output-shaft motor model from stall and no-load endpoints.
% Inputs to evaluate are signed current target [A], speed [rad/s], voltage [V],
% and current bound [A]. This ideal current regulator is not MDD20A PWM firmware.
%motor_gobilda Specifications, derived coefficients, shaft model and motor-only test.
%   m = motor_gobilda(false); % Used by rover_setup; no figures
%   m = motor_gobilda(true);  % Check endpoints and plot torque/current vs output RPM
% Source checked 2026-10-11: https://www.gobilda.com/5203-series-yellow-jacket-planetary-gear-motor-19-2-1-ratio-24mm-length-8mm-rex-shaft-312-rpm-3-3-5v-encoder/
% Output-shaft quantities already include the gearbox. Do not gear them twice.
if nargin<1, run_test=false; end
motor.name='goBILDA 312 RPM';
motor.gear_ratio=19.2;
motor.rated_voltage=12;
motor.no_load_rpm=312;
motor.stall_torque_Nm=24.3*0.0980665;
motor.stall_current=9.2;
motor.no_load_current=0.25;
% At stall, back EMF is zero, so R is voltage/current. Kt converts current
% to output torque; Ke models speed-dependent voltage; b fits no-load loss.
motor.R=motor.rated_voltage/motor.stall_current;
motor.omega0=motor.no_load_rpm*2*pi/60;
motor.Kt=motor.stall_torque_Nm/motor.stall_current;
motor.Ke=(motor.rated_voltage-motor.R*motor.no_load_current)/motor.omega0;
motor.b=motor.Kt*motor.no_load_current/motor.omega0;
% Empirical output-shaft fit: torque=Kt*I-b*omega, V=R*I+Ke*omega.
% Kt and Ke are effective coefficients, not lossless equal SI constants.
% Viscous loss is only an approximation, especially near zero speed.
spec=motor;
motor.evaluate=@(i,w,V,Imax) evaluate(i,w,V,Imax,spec);
motor.current_for_torque=@(tau,w) (tau+spec.b*w)/spec.Kt;
if run_test
    assert(abs(motor.Kt*motor.stall_current-motor.stall_torque_Nm)<1e-10);
    assert(abs(motor.Kt*motor.no_load_current-motor.b*motor.omega0)<1e-10);
    assert(abs(motor.R*motor.no_load_current+motor.Ke*motor.omega0-12)<1e-10);
    for w=[-motor.omega0/2 0 motor.omega0/2]
        a=evaluate(100,w,12,0.25*motor.stall_current,spec);
        z=evaluate(-100,-w,12,0.25*motor.stall_current,spec);
        assert(abs(a.torque+z.torque)<1e-10);
        assert(abs(a.voltage)<=12+1e-10);
        assert(abs(a.current)<=0.25*motor.stall_current+1e-10);
    end
    rpm=linspace(0,motor.no_load_rpm,200);
    w=rpm*2*pi/60;
    current=(12-motor.Ke*w)/motor.R;
    torque=motor.Kt*current-motor.b*w;
    figure('Name',[motor.name ' motor-only test']);
    subplot(2,1,1);plot(rpm,torque);grid on;
    xlabel('Output speed [RPM]');ylabel('Torque [N m]');
    title('12 V endpoint curve: NOT a continuous safe operating envelope');
    subplot(2,1,2);plot(rpm,current);grid on;
    xlabel('Output speed [RPM]');ylabel('Current [A]');
    fprintf('%s: endpoint and signed-model checks passed.\n',motor.name);
end
end

function out=evaluate(command,omega,Vmax,Imax,m)
% Ideal fast signed current regulation, constrained by terminal voltage.
% Assumes bidirectional drive and a bus that can absorb braking energy.
% Intersect the requested current range with the range the supply voltage
% can produce at this speed. Reverse motion/current use the same signed equations.
lo=max(-Imax,(-Vmax-m.Ke*omega)/m.R);
hi=min(Imax,( Vmax-m.Ke*omega)/m.R);
if lo>hi
    error('Motor:Overspeed','No feasible current: add driver/bus dynamics.');
end
out.current=min(hi,max(lo,command));
out.voltage=m.R*out.current+m.Ke*omega;
out.torque=m.Kt*out.current-m.b*omega;
out.torque_min=m.Kt*lo-m.b*omega;
out.torque_max=m.Kt*hi-m.b*omega;
end

