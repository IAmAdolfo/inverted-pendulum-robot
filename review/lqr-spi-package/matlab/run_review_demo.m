function run_review_demo(repo_root)
% Produces example parameter and trace files under this package's demo-output/.
% The demo explicitly chooses Pololu motors and the 97 mm wheel diameter.
% Outputs are regenerated on every run; keep your selected design separately.
% Demonstration using repository defaults, NOT a selected final hardware design.
% Usage: run_review_demo('C:\...\inverted-pendulum-robot')
here=fileparts(mfilename('fullpath')); package=fileparts(here);
oldpath=path; restore=onCleanup(@()path(oldpath));
addpath(fullfile(repo_root,'matlab'),fullfile(repo_root,'matlab','model'),here);
s=rover_setup(false,'pololu4752',struct('wheel_diameter',0.097));
K=lab_gain(s);
% EXAMPLE integration limits. Confirm motor count, battery and limits yourself.
L=struct('motors',[2 2],'max_force_N',10,'max_duty',0.25, ...
    'max_angle_rad',15*pi/180,'battery_min_V',10,'battery_max_V',12.7, ...
    'max_wheel_rad_s',50);
out=fullfile(package,'demo-output'); if ~exist(out,'dir'),mkdir(out);end
c=rover_export_config(s,K,L,fullfile(out,'rover_parameters.h'));
result=simulate_voltage_hold(s,K,c);
save(fullfile(out,'voltage_hold_demo.mat'),'s','K','L','c','result');
T=array2table([result.t result.x result.log], 'VariableNames', ...
    [{'t_s','position_m','velocity_m_s','theta_rad','omega_rad_s'},result.columns]);
writetable(T,fullfile(out,'voltage_hold_demo.csv'));
[f,msg]=fopen(fullfile(out,'demo_report.txt'),'w');assert(f>=0,msg);cl=onCleanup(@()fclose(f));
fprintf(f,'DEMONSTRATION ONLY: repository nominal geometry, four motors assumed.\n');
fprintf(f,'K = [%.10g %.10g %.10g %.10g]\n',K);
fprintf(f,'Local voltage-hold pole radius: %.9g\n',max(abs(result.sampled_voltage_poles)));
fprintf(f,'Tilt stop reached: %d\nFailure: %s\n',result.fell,result.failure);
fprintf(f,'Modeled peak current per motor: %.8g A\n',result.peak_current_A);
fprintf(f,'Between-sample current estimate exceeded command bound: %d\n',result.current_bound_exceeded);
fprintf(f,'Final [m m/s rad rad/s]: %.9g %.9g %.9g %.9g\n',result.final_state);
fprintf(f,'No hardware validation; exported header remains disarmed.\n');
disp(result.final_state);disp('Demo exported to demo-output; firmware placeholder unchanged.');
end
