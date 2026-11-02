function r=lab_inspect(folder,id)
% Plots one previously saved run, including state and actuator histories.
% Angles are converted to degrees for display only; the stored states use radians.
% Use this after ranking to inspect saturation and transient behavior.
% Inspect saved time histories without rerunning a simulation.
% lab_run saved a record in runs/run_XXXXX.mat. This function reads
% that record for plotting; it does not repeat or modify the simulation.
a=load(fullfile(folder,'runs',sprintf('run_%05d.mat',id)));
assert(isfield(a.record,'trace'),'No trace (error or save_traces=false).');r=a.record.trace;
figure('Name',sprintf('Saved run %d',id));
labels={'Position [m]','Speed [m/s]','Angle [deg]','Rate [deg/s]'};
X=r.X;X(:,3:4)=X(:,3:4)*180/pi;
for j=1:4,subplot(4,2,j);plot(r.t,X(:,j));ylabel(labels{j});grid on;end
subplot(4,2,[5 6]);plot(r.t,[r.F_requested r.F_applied r.F_min r.F_max]);
ylabel('Force [N]');legend('Requested','Applied','Minimum','Maximum');grid on;
subplot(4,2,7);plot(r.t,r.current_A_per_motor);ylabel('Motor current [A]');xlabel('Time [s]');grid on;
subplot(4,2,8);plot(r.t,r.voltage_V_per_motor);ylabel('Terminal voltage [V]');xlabel('Time [s]');grid on;
disp(a.record.metrics);
end
