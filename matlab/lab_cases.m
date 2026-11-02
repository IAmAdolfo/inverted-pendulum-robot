function cases=lab_cases(c)
% Expands each sweep axis into every combination, assigning stable case IDs.
% These IDs name saved run files; max_runs prevents an accidental oversized sweep.
% Cartesian grid in deterministic field order. Last axis varies fastest.
% lab_config creates axes such as initial_angle_deg=[5,10,15].
% Nested loops below form EVERY combination across axes, creating one
% struct row per simulation that lab_run can reproduce and save.
names=fieldnames(c.axes);cases=struct('case_id',1);
for j=1:numel(names)
 values=c.axes.(names{j});
 validateattributes(values,{'numeric'},{'vector','real','finite','nonempty'});
 assert(numel(unique(values))==numel(values),'Duplicate axis values.');
 next=struct([]);
 for k=1:numel(cases)
  for v=values(:)'
   row=cases(k);row.(names{j})=v;next=[next;row]; %#ok<AGROW>
  end
 end
 cases=next;
 assert(numel(cases)<=c.max_runs,'Lab:Size','Grid exceeds max_runs. Narrow the grid or explicitly raise max_runs.');
end
for k=1:numel(cases),cases(k).case_id=k;end
end
