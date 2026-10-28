function fig=lab_plot(folder,xname,yname,metric,filters)
% Displays one exact two-axis slice of the results; it does not average repetitions.
% Filter every other varying axis so each colored cell corresponds to one case.
% Gray cells represent missing/error results, not successful recovery.
%LAB_PLOT Exact-grid map. Filters required for additional varying axes.
% lab_plot(folder,'wheel_diameter','initial_angle_deg','pass')
% lab_plot(folder,'q_angle_multiplier','r_multiplier','settling_time_s', ...
%   struct('initial_angle_deg',10,'q_position_multiplier',1))
if nargin<5,filters=struct;end
T=lab_table(folder);names=fieldnames(filters);
for k=1:numel(names),T=T(T.(names{k})==filters.(names{k}),:);end
assert(~isempty(T),'No matching runs.');
assert(ismember(metric,T.Properties.VariableNames),'Metric not available.');
x=unique(T.(xname));y=unique(T.(yname));Z=nan(numel(y),numel(x));
for i=1:numel(x)
 for j=1:numel(y)
  rows=T.(xname)==x(i)&T.(yname)==y(j);
  assert(nnz(rows)<=1,'Multiple cases per cell. Filter remaining axes; do not hide worst cases by averaging.');
  if any(rows)&&T.status(rows)=="ok",Z(j,i)=double(T.(metric)(rows));end
 end
end
fig=figure('Name',metric,'Visible','off');
imagesc(1:numel(x),1:numel(y),Z,'AlphaData',~isnan(Z));set(gca,'YDir','normal','Color',[.8 .8 .8]);
xticks(1:numel(x));xticklabels(string(x));yticks(1:numel(y));yticklabels(string(y));
xlabel(xname,'Interpreter','none');ylabel(yname,'Interpreter','none');
title([metric ' (gray = error/missing)'],'Interpreter','none');colorbar;
saveas(fig,fullfile(folder,[metric '_' xname '_' yname '.png']));set(fig,'Visible','on');
end
