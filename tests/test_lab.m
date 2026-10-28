function test_lab
% Regression checks for case construction, metrics, simulator parity and saved runs.
% Temporary original_sim.m is removed on cleanup; experiment outputs go under results.
% Assertions fail fast when numerical behavior or experiment bookkeeping changes.
root=fileparts(fileparts(mfilename('fullpath')));addpath(root,fullfile(root,'model'));
c=lab_config('wheel');cases=lab_cases(c);assert(numel(cases)==25);
[s,~]=lab_build(c,cases(1));assert(abs(s.wheel_radius-.03)<1e-12);
c=lab_config('payload');[s,~]=lab_build(c,struct('case_id',1,'payload_kg',2));
assert(s.M==5 && s.total_mass==7.5);
c=lab_config('tuning');[s,~]=lab_build(c,struct('case_id',1,'q_angle_multiplier',4,'r_multiplier',2));
b=rover_setup(false,c.motor,c.base);assert(abs(s.Q(3,3)/b.Q(3,3)-4)<1e-12);assert(abs(s.R/b.R-2)<1e-12);
% Synthetic adaptive/duplicate timeline: constant 2 A must yield RMS=2.
r=struct('t',[0;.1;.1;1;2],'X',zeros(5,4),'fell',false,'fall_time',NaN, ...
 'setup',struct('x_ref',zeros(4,1),'duration',2,'battery_voltage',11.1,'current_limit',3), ...
 'current_A_per_motor',2*ones(5,1),'current_command_A',2*ones(5,1), ...
 'voltage_V_per_motor',ones(5,1),'sampled_poles',[.9;.8;.7;.6]);
m=lab_metrics(r,c.criteria);assert(m.pass&&m.settling_time_s==0&&m.rms_current_A==2&&m.saturation_fraction==0);
r.X(end,3)=1;m=lab_metrics(r,c.criteria);assert(~m.pass&&~m.settled);
r.X(:)=0;r.fell=true;m=lab_metrics(r,c.criteria);assert(~m.pass);
% Regression against the supplied simulator, without replacing its physics.
legacy=fullfile(root,'legacy');copyfile(fullfile(legacy,'digital_lqr_sim.m'),fullfile(root,'tests','original_sim.m'));
f=fullfile(root,'tests','original_sim.m');txt=fileread(f);txt=strrep(txt,'function result = digital_lqr_sim','function result = original_sim');fid=fopen(f,'w');fwrite(fid,txt);fclose(fid);
cleanup=onCleanup(@()delete(f));addpath(fullfile(root,'tests'));
s=rover_setup(false,'pololu4752',struct('duration',1,'initial_angle_deg',5));
a=original_sim(false,[],[],s);b=digital_lqr_sim(false,[],[],s);
assert(norm(a.X(end,:)-b.X(end,:))<1e-9,'Baseline regression.');
assert(norm(a.K-b.K)<1e-9);
% End-to-end checkpoint, saved trace, deterministic resume and candidate transfer.
c=lab_config('smoke');c.base.duration=2;c.axes.initial_angle_deg=[1 5];
[T,folder]=lab_run(c);assert(height(T)==2&&all(T.status=="ok"));
T2=lab_run(c,folder);assert(isequaln(T,T2));
v=lab_candidate(folder,1,'battery');assert(isequal(v.candidate_K,[T.K1(1) T.K2(1) T.K3(1) T.K4(1)]));
% Unsupported configuration errors remain visible rows.
c.axes=struct('wheel_diameter',-1);[E,~]=lab_run(c);assert(E.status=="error"&&~E.pass);
fprintf('ALL CONTROLS LAB TESTS PASSED.\n');
end

