function c = rover_export_config(s,K,L,header_path)
% Creates a C-compatible parameter structure from the selected setup, gain and limits.
% Optional header_path writes a review header; no existing STM32 file is auto-installed.
% hardware_reviewed remains false regardless of simulation success.
% Export an explicitly selected simulation setup. Does NOT certify hardware.
% L must define motors, max_force_N, max_duty, max_angle_rad,
% battery_min_V, battery_max_V, max_wheel_rad_s. Current bound comes from s.
assert(strcmp(s.motor_choice,'pololu4752'),'Select the confirmed Pololu 4752.');
assert(abs(s.wheel_diameter-0.097)<1e-9,'Confirm wheel calibration before changing diameter.');
validateattributes(K,{'numeric'},{'size',[1 4],'real','finite'});
validateattributes(L.motors,{'numeric'},{'size',[1 2],'integer','positive','<=',16});
assert(sum(L.motors)==s.motor_count,'Channel motor allocation must match simulation.');
assert(L.motors(1)==L.motors(2),'Straight-line allocation requires equal motors per side.');
names={'max_force_N','max_duty','max_angle_rad','battery_min_V','battery_max_V','max_wheel_rad_s'};
for k=1:numel(names)
    validateattributes(L.(names{k}),{'numeric'},{'scalar','real','finite','positive'});
end
assert(L.max_duty<=1 && L.max_angle_rad<pi/2 && L.battery_max_V>L.battery_min_V);
assert(isfinite(s.current_limit) && s.current_limit>0);
c=struct('K',K,'sample_s',s.Ts,'radius_m',s.wheel_radius,'counts_per_rev',1920, ...
    'resistance_ohm',s.motor.R,'kt_Nm_A',s.motor.Kt,'ke_V_s_rad',s.motor.Ke, ...
    'viscous_Nm_s_rad',s.motor.b,'motors',L.motors, ...
    'model_current_limit_A',s.current_limit,'max_force_N',L.max_force_N, ...
    'max_duty',L.max_duty,'max_angle_rad',L.max_angle_rad, ...
    'battery_min_V',L.battery_min_V,'battery_max_V',L.battery_max_V, ...
    'max_wheel_rad_s',L.max_wheel_rad_s,'hardware_reviewed',false);
if nargin<4 || isempty(header_path), return; end
[f,msg]=fopen(header_path,'w'); assert(f>=0,msg); closefile=onCleanup(@()fclose(f));
fprintf(f,'#ifndef ROVER_PARAMETERS_H\n#define ROVER_PARAMETERS_H\n#include "rover_control.h"\n');
fprintf(f,'/* Exported %s. Model assumptions only; hardware_reviewed remains false. */\n',datestr(now,31));
fprintf(f,'#define ROVER_PARAMETERS_EXPORTED 1\nstatic const RoverConfig ROVER_CONFIG = {\n');
fprintf(f,'    .K = {%.9ef, %.9ef, %.9ef, %.9ef},\n',K);
fields=fieldnames(c);
for k=1:numel(fields)
    name=fields{k};
    if strcmp(name,'K'), continue; end
    if strcmp(name,'motors')
        fprintf(f,'    .motors = {%u, %u},\n',c.motors);
    elseif strcmp(name,'hardware_reviewed')
        fprintf(f,'    .hardware_reviewed = false\n');
    else
        fprintf(f,'    .%s = %.9ef,\n',name,c.(name));
    end
end
fprintf(f,'};\n#endif\n');
end
