function T=lab_table(folder)
% Collects saved per-case records into a table without rerunning the physics.
% Missing records stay pending; simulation exceptions stay visible as error rows.
% NaN marks unavailable numerical results rather than a measured zero.
a=load(fullfile(folder,'manifest.mat'));cases=a.manifest.cases;
T=struct2table(cases);n=height(T);
T.status=repmat("pending",n,1);T.failure_reason=strings(n,1);T.error_message=strings(n,1);
T.pass=false(n,1);T.seed=nan(n,1);
for k=1:n
 path=fullfile(folder,'runs',sprintf('run_%05d.mat',k));
 if ~isfile(path),continue;end
 a=load(path,'record');r=a.record;T.status(k)=string(r.status);T.seed(k)=r.seed;
 T.error_message(k)=string(r.error_message);
 if strcmp(r.status,'error'),T.failure_reason(k)="simulation_error";continue;end
 names=fieldnames(r.metrics);
 for j=1:numel(names)
  key=names{j};v=r.metrics.(key);
  if ~ismember(key,T.Properties.VariableNames)
   if islogical(v),T.(key)=false(n,1);elseif isnumeric(v),T.(key)=nan(n,1);else,T.(key)=strings(n,1);end
  end
  if ischar(v),v=string(v);end
  T.(key)(k)=v;
 end
 for j=1:4
  key=sprintf('K%d',j);if ~ismember(key,T.Properties.VariableNames),T.(key)=nan(n,1);end
  T.(key)(k)=r.K(j);
 end
end
end
