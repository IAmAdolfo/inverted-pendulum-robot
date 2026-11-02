function [T,folder]=lab_run(c,folder)
% Coordinates simulation cases, reproducible random seeds, checkpoint files and CSVs.
% Each run record stores inputs, K, outcomes and optional traces for later inspection.
% Resuming requires identical configuration AND source text, including comments.
%LAB_RUN Checkpointed sweep. Resume: lab_run(c,existing_folder).
% Errors are recorded separately from physical falls. Never silently omitted.
% Top-level experiment runner: c=lab_config('angle') defines the study,
% lab_cases expands it, lab_build prepares each case, digital_lqr_sim
% simulates it, and lab_metrics judges its trace. Results are saved to disk.
lab_start;cases=lab_cases(c);
assert(any(strcmp(c.gain_policy,{'fixed','redesign'})),'Invalid gain policy.');
assert(all(c.criteria.state_tolerance>0)&&numel(c.criteria.state_tolerance)==4);
assert(c.criteria.hold_s>0&&c.criteria.max_settling_s>=0);
if strcmp(c.gain_policy,'fixed')
 assert(~any(startsWith(fieldnames(c.axes),'q_')) && ~isfield(c.axes,'r_multiplier'), ...
  'Weight sweeps require gain_policy=redesign.');
end
nominal=rover_setup(false,c.motor,c.base);Knom=lab_gain(nominal);
if isfield(c,'candidate_K'),Knom=c.candidate_K;end
% A new experiment saves a manifest and source snapshot. The resume branch
% compares that snapshot so results from different code cannot be mixed.
if nargin<2
 if ~isfolder(c.output_root),mkdir(c.output_root);end
 folder=tempname(c.output_root);mkdir(folder);mkdir(fullfile(folder,'runs'));
 manifest=struct('config',c,'cases',cases,'created',datestr(now,30), ...
  'matlab_version',version,'nominal_K',Knom);
 save(fullfile(folder,'manifest.mat'),'manifest');
 root=fileparts(mfilename('fullpath'));snapshot=fullfile(folder,'code');mkdir(snapshot);
 copyfile(fullfile(root,'*.m'),snapshot);copyfile(fullfile(root,'model'),fullfile(snapshot,'model'));
 fid=fopen(fullfile(folder,'experiment.md'),'w');
 fprintf(fid,'# %s\n\nCreated: %s\n\n%s\n\nGain policy: %s\nRuns: %d\n\nQuestion:\n\nFinding:\n\nDecision:\n', ...
  c.name,manifest.created,c.criteria_note,c.gain_policy,numel(cases));fclose(fid);
else
 a=load(fullfile(folder,'manifest.mat'),'manifest');
 assert(isequaln(a.manifest.config,c),'Lab:Resume','Configuration differs; start a new experiment.');
 root=fileparts(mfilename('fullpath'));
 active=[dir(fullfile(root,'*.m'));dir(fullfile(root,'model','*.m'))];
 for j=1:numel(active)
  f=active(j);rel=f.name;if endsWith(f.folder,[filesep 'model']),rel=fullfile('model',f.name);end
  archived=fullfile(folder,'code',rel);
  assert(isfile(archived)&&strcmp(fileread(fullfile(f.folder,f.name)),fileread(archived)), ...
   'Lab:Resume','Code changed since experiment creation; start a new experiment.');
 end
end
fprintf('Experiment: %s\n%d cases. Results: %s\n',c.name,numel(cases),folder);
for k=1:numel(cases)
 target=fullfile(folder,'runs',sprintf('run_%05d.mat',k));
 if isfile(target),continue;end
 row=cases(k);record=struct('case',row,'seed',c.seed+k,'status','error', ...
  'error_id','','error_message','','metrics',struct,'K',nan(1,4));
% A case-specific seed makes noisy repeats reproducible without permanently
% changing the caller's random-number stream.
 previous=rng;restore=onCleanup(@()rng(previous));rng(record.seed,'twister');
 try
  [s,o]=lab_build(c,row);
  if strcmp(c.gain_policy,'fixed'),o.K=Knom;end
  r=digital_lqr_sim(false,[],[],s,o);
  record.metrics=lab_metrics(r,c.criteria);record.K=r.K;
  record.setup=r.setup;record.options=o;record.status='ok';
  if c.save_traces,record.trace=r;end
 catch ME
  record.error_id=ME.identifier;record.error_message=ME.message;
 end
 clear restore
% Write a temporary record before renaming it to the checkpoint filename.
% The summary is rebuilt from saved records, including failed simulations.
 temporary=[target '.tmp'];save(temporary,'record','-mat');movefile(temporary,target);
 fprintf('[%d/%d] %s\n',k,numel(cases),record.status);
 % Rebuild CSV each run so partial experiments remain inspectable.
 T=lab_table(folder);writetable(T,fullfile(folder,'summary.csv'));
end
T=lab_table(folder);writetable(T,fullfile(folder,'summary.csv'));
fprintf('Finished. %d/%d cases passed; %d simulation errors.\n',sum(T.pass),height(T),sum(T.status=="error"));
end
