function test_review_package(repo_root)
% Builds a host MEX gateway, tests mocked HAL/SPI behavior, then checks 500
% C-versus-MATLAB cases. The demo regenerates output files as part of the run.
% This compiler executes on the PC; it does not build or flash the ARM firmware.
here=fileparts(mfilename('fullpath')); pkg=fileparts(here);
run_review_demo(repo_root);
S=load(fullfile(pkg,'demo-output','voltage_hold_demo.mat')); c=S.c;
% MATLAB chooses an installed supported host C compiler. This is not ARM build.
mex('-R2018a',['-I' fullfile(pkg,'demo-output')], ...
    ['-I' fullfile(pkg,'firmware')], ...
    ['-I' fullfile(pkg,'tests','stubs')], ...
    ['-I' fullfile(pkg,'vendor','bosch')], ...
    fullfile(pkg,'tests','rover_mex.c'),fullfile(pkg,'firmware','rover_control.c'), ...
    fullfile(pkg,'firmware','rover_stm32.c'),fullfile(pkg,'tests','stm32_adapter_test.c'), ...
    fullfile(pkg,'firmware','rover_bmi088.c'),fullfile(pkg,'firmware','rover_tilt.c'), ...
    fullfile(pkg,'tests','bmi_adapter_test.c'), ...
    '-outdir',fullfile(pkg,'tests'),'-output','rover_mex');
oldpath=path; restore=onCleanup(@()path(oldpath));addpath(fullfile(pkg,'tests'));
rover_mex();
% Restore caller RNG state on exit. A fixed seed makes comparison failures
% repeatable, while the tolerance allows C float versus MATLAB double rounding.
oldrng=rng; restorerng=onCleanup(@()rng(oldrng));rng(4752);
for k=1:500
    w=randn(1,2)*3;
    V=10+2.6*rand;
    x=[randn*0.3; mean(w)*c.radius_m; randn*0.03; randn*0.1];
    F=-c.K*x; a=force_to_pwm(c,F,w,V);
    y=rover_mex(x,zeros(4,1),w,V,c.sample_s);
    expected=[0 F a.limited_force_N a.estimated_force_N a.feasible_min_N ...
        a.feasible_max_N a.current_A a.voltage_V a.duty double(a.saturated)];
    assert(max(abs(y-expected)./(1+abs(expected)))<2e-5,'C/MATLAB mismatch');
end
fprintf('500 C/MATLAB LQR + force-to-PWM comparisons passed.\n');
assert(~c.hardware_reviewed,'Export must remain unarmed');
% Finite simulation is a diagnostic, not a pass/fail hardware certificate.
assert(all(isfinite(S.result.x(:))));
fprintf('Voltage-hold run: fell=%d, current bound exceeded=%d, local stable=%d\n', ...
    S.result.fell,S.result.current_bound_exceeded,S.result.local_stable);
compare_voltage_cases(repo_root);
end
