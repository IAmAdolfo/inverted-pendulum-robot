function lab_start
%LAB_START Add only active code, never legacy files or archived result code.
root=fileparts(mfilename('fullpath'));
addpath(root,fullfile(root,'model'),fullfile(root,'tests'));
fprintf('Controls Lab ready. Start with c=lab_config(''smoke''); lab_run(c);\n');
end
