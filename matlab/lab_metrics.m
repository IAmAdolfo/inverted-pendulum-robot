function m=lab_metrics(r,c)
% Converts a simulated trace into settling, travel, current and failure statistics.
% Pass is an example requirements check, not a guarantee of hardware stability.
% Use time-weighted integrals because adaptive ODE output is not evenly spaced.
% Time-weighted statistics on adaptive ODE output with duplicate boundaries.
% Inputs come from digital_lqr_sim: t is simulation time and each row
% of X is [position, speed, lean, angular rate]. The booleans below
% indicate whether the USER-SELECTED criteria were satisfied, not whether
% a physical rover has actually been demonstrated to balance.
t=r.t;X=r.X;elapsed=t(end)-t(1);assert(elapsed>0,'Empty simulation.');
assert(all(isfinite(X(:)))&&all(diff(t)>=0),'Invalid simulation state.');
err=abs(X-r.setup.x_ref');inside=all(err<=c.state_tolerance',2);
% Settling starts after the LAST out-of-tolerance sample, so a brief early
% visit near upright does not count as sustained balance.
lastbad=find(~inside,1,'last');
if isempty(lastbad),entry=1;else,entry=lastbad+1;end
m=struct;m.completed=~r.fell && t(end)>=r.setup.duration-1e-8;
m.settling_time_s=NaN;m.settled=false;
if entry<=numel(t) && m.completed && t(end)-t(entry)>=c.hold_s
 m.settled=true;m.settling_time_s=t(entry);
end
m.fell=r.fell;m.fall_time_s=r.fall_time;
m.peak_displacement_m=max(err(:,1));m.peak_speed_mps=max(abs(X(:,2)));
m.peak_angle_deg=max(abs(X(:,3)))*180/pi;
m.peak_current_A=max(abs(r.current_A_per_motor));
m.rms_current_A=sqrt(trapz(t,r.current_A_per_motor.^2)/elapsed);
m.angle_iae_rad_s=trapz(t,err(:,3));
% Compare requested held CURRENT with actual current: force mismatch alone
% includes viscous drift during a hold and is not a saturation detector.
limited=abs(r.current_command_A-r.current_A_per_motor)>1e-6;
m.saturation_fraction=trapz(t,double(limited))/elapsed;
m.voltage_limit_fraction=trapz(t,double(abs(r.voltage_V_per_motor)>=r.setup.battery_voltage-1e-6))/elapsed;
m.current_limit_fraction=trapz(t,double(abs(r.current_A_per_motor)>=r.setup.current_limit-1e-6))/elapsed;
m.final_position_m=X(end,1);m.final_speed_mps=X(end,2);
m.final_angle_deg=X(end,3)*180/pi;m.final_rate_deg_s=X(end,4)*180/pi;
m.sampled_pole_radius=max(abs(r.sampled_poles));
% Poles are nominal no-delay/no-noise diagnostics; not a delay stability proof.
m.pass=m.settled && m.settling_time_s<=c.max_settling_s && ...
 m.peak_displacement_m<=c.max_travel_m && m.peak_speed_mps<=c.max_speed_mps && ...
 m.peak_current_A<=c.max_current_A;
reasons={};
if m.fell,reasons{end+1}='fell';end
if ~m.completed && ~m.fell,reasons{end+1}='incomplete';end
if ~m.settled,reasons{end+1}='not_settled';
elseif m.settling_time_s>c.max_settling_s,reasons{end+1}='slow_settling';end
if m.peak_displacement_m>c.max_travel_m,reasons{end+1}='travel';end
if m.peak_speed_mps>c.max_speed_mps,reasons{end+1}='speed';end
if m.peak_current_A>c.max_current_A,reasons{end+1}='current';end
m.failure_reason=strjoin(reasons,';');
end
