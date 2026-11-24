function summary=compare_voltage_cases(repo_root)
% Compares the same nominal K across five lean/actuator-envelope cases.
% The CSV includes failures as well as recoveries; larger caps are model comparisons.
here=fileparts(mfilename('fullpath'));pkg=fileparts(here);
oldpath=path;restore=onCleanup(@()path(oldpath));addpath(fullfile(repo_root,'matlab'),fullfile(repo_root,'matlab','model'),here);
s0=rover_setup(false,'pololu4752',struct('wheel_diameter',0.097,'duration',8));
K=lab_gain(s0);
angle=[1 5 -5 5 -5];duty=[0.25 0.25 0.25 1 1];force=[10 10 10 100 100];
rows=zeros(numel(angle),11);
for j=1:numel(angle)
    s=s0;s.x0=[0;0;angle(j)*pi/180;0];
    L=struct('motors',[2 2],'max_force_N',force(j),'max_duty',duty(j), ...
       'max_angle_rad',15*pi/180,'battery_min_V',10,'battery_max_V',12.7,'max_wheel_rad_s',50);
    c=rover_export_config(s,K,L);r=simulate_voltage_hold(s,K,c);
    rows(j,:)=[angle(j),duty(j),force(j),r.fell,~isempty(r.failure), ...
       r.current_bound_exceeded,r.peak_current_A,r.final_state'];
end
summary=array2table(rows,'VariableNames',{'initial_deg','duty_cap','force_cap_N', ...
    'tilt_stop','model_failure','current_bound_exceeded','peak_current_A', ...
    'final_position_m','final_velocity_m_s','final_theta_rad','final_omega_rad_s'});
writetable(summary,fullfile(pkg,'demo-output','voltage_case_comparison.csv'));
disp(summary);
fprintf('Full-duty cases are modeling comparisons, NOT hardware authorization or recommended limits.\n');
end
