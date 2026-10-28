function a=force_to_pwm(c,F,w,V)
% Inputs: total force F [N], two output-shaft speeds w [rad/s], battery V [V].
% Output fields contain predicted current/voltage and signed duty for each side.
% This matches rover_force_to_pwm in firmware/rover_control.c, not a current sensor.
% MATLAB reference for rover_force_to_pwm.c. Equal torque per motor, two sides.
validateattributes(w,{'numeric'},{'size',[1 2],'real','finite'});
assert(isfinite(F) && isfinite(V) && V>=c.battery_min_V && V<=c.battery_max_V,'Invalid force/battery.');
assert(all(abs(w)<=c.max_wheel_rad_s),'Implausible wheel speed.');
scale=sum(c.motors)/c.radius_m;
vmax=V*c.max_duty;
% At each side speed, allowable voltage gives a current interval via
% V = R*I + Ke*w. Intersect both intervals after converting them to total force.
ilo=max(-c.model_current_limit_A,(-vmax-c.ke_V_s_rad*w)/c.resistance_ohm);
ihi=min( c.model_current_limit_A,( vmax-c.ke_V_s_rad*w)/c.resistance_ohm);
assert(all(ilo<=ihi),'No feasible current within estimated limits.');
lo=max([-c.max_force_N,scale*(c.kt_Nm_A*ilo-c.viscous_Nm_s_rad*w)]);
hi=min([ c.max_force_N,scale*(c.kt_Nm_A*ihi-c.viscous_Nm_s_rad*w)]);
assert(lo<=hi,'No common feasible force for both sides.');
a.requested_force_N=F; a.feasible_min_N=lo; a.feasible_max_N=hi;
a.limited_force_N=min(hi,max(lo,F));
% Convert the limited force back to per-motor current and then terminal voltage.
% DIR follows the sign of this voltage; braking force can still use positive voltage.
a.current_A=(a.limited_force_N/scale+c.viscous_Nm_s_rad*w)/c.kt_Nm_A;
a.voltage_V=c.resistance_ohm*a.current_A+c.ke_V_s_rad*w;
a.duty=max(-c.max_duty,min(c.max_duty,a.voltage_V/V));
a.estimated_force_N=sum(c.motors.*(c.kt_Nm_A*a.current_A-c.viscous_Nm_s_rad*w))/c.radius_m;
a.saturated=abs(F-a.limited_force_N)>1e-5;
end
