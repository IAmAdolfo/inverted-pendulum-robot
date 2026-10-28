% Interactive entry script: select an experiment preset, preview its cases, then run.
% The active preset below is noise; choosing smoke in lab_config gives a smaller trial.
% This script writes simulation results, not firmware or motor commands.
% CONTROLS LAB: edit the experiment name and requirements, then Run.
% Begin with smoke. See README.md before large grids or design selection.
lab_start
config = lab_config('noise');
% config.base.wheel_diameter = 0.097;   % m
% config.criteria.max_travel_m = 1.5; % replace with actual requirement
% Preview the full grid before execution:
disp(struct2table(lab_cases(config)))
[results, experiment_folder] = lab_run(config);
disp(results)
% lab_inspect(experiment_folder, 1)
% Resume using lab_run(config, experiment_folder).
