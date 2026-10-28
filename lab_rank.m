function G=lab_rank(folder,design_fields)
% Groups identical designs across scenarios to build a conservative shortlist.
% All-pass designs rank first, then pass fraction and worst-case travel.
% This ranking only covers scenarios actually simulated, not all possible disturbances.
% Group candidates across scenarios. Rank by all-pass first, then worst travel.
% This is a transparent shortlist, NOT a universal optimality score.
% lab_rank(folder,{'q_angle_multiplier','r_multiplier','q_position_multiplier'})
T=lab_table(folder);assert(~isempty(design_fields),'Specify design fields.');
[G,~,group]=unique(T(:,design_fields),'rows');n=height(G);
G.all_pass=false(n,1);G.pass_fraction=zeros(n,1);G.scenario_count=zeros(n,1);
G.worst_travel_m=inf(n,1);G.worst_settling_s=inf(n,1);
for i=1:n
 rows=group==i;G.scenario_count(i)=nnz(rows);
 G.all_pass(i)=all(T.pass(rows));G.pass_fraction(i)=mean(T.pass(rows));
 if all(T.status(rows)=="ok")
  G.worst_travel_m(i)=max(T.peak_displacement_m(rows));
  st=T.settling_time_s(rows);if all(isfinite(st)),G.worst_settling_s(i)=max(st);end
 end
end
G=sortrows(G,{'all_pass','pass_fraction','worst_travel_m'},{'descend','descend','ascend'});
writetable(G,fullfile(folder,'candidate_comparison.csv'));
end
