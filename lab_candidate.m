function c=lab_candidate(folder,id,preset)
% Loads a saved successful simulation and carries its exact setup and K forward.
% Status ok means the simulation executed; inspect its metrics to determine balance.
% The next robustness experiment keeps this selected gain instead of silently retuning.
% Carry a selected design and its exact gain into a robustness experiment.
a=load(fullfile(folder,'runs',sprintf('run_%05d.mat',id)));rec=a.record;
assert(strcmp(rec.status,'ok'),'Select a successfully simulated case.');
c=lab_config(preset);assert(strcmp(c.gain_policy,'fixed'),'Select a robustness preset.');
s=rec.setup;c.motor=s.motor_choice;
% Preserve all documented setup INPUT fields, including driver settings.
default=rover_setup(false,c.motor);source=fileread(which('rover_setup'));
tokens=regexp(source,'setup\.(\w+)\s*=','tokens');
% Only fields preceding the override application are user inputs.
% Discover only the setup input section, excluding derived mass and motor fields.
% The field-name scan depends on source structure; keep input declarations explicit.
source=extractBefore(string(source),'assert(isstruct(overrides)');
inputs=regexp(char(source),'setup\.(\w+)\s*=','tokens');
for k=1:numel(inputs),key=inputs{k}{1};if isfield(default,key),c.base.(key)=s.(key);end,end
c.candidate_K=rec.K;c.source_experiment=folder;c.source_case=id;
c.name=[preset '_candidate_' num2str(id)];
end
