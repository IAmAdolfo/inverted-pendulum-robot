function lab_start
% Path setup for the active lab functions, model, and tests.
% Avoid genpath: legacy copies have identical function names and can shadow this model.
%LAB_START Add only active code, never legacy files or archived result code.
% Find this script's directory rather than relying on MATLAB's Current Folder.
% MATLAB searches folders on its path when another script calls a function.
% Only the active model and tests are added so legacy functions cannot replace them.
root=fileparts(mfilename('fullpath'));
addpath(root,fullfile(root,'model'),fullfile(root,'tests'));
fprintf('Controls Lab ready. Start with c=lab_config(''smoke''); lab_run(c);\n');
end
