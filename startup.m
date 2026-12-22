% MATLAB runs this when started in the repo root, including `matlab -batch "check"`.
openProject(fileparts(mfilename("fullpath")));
% Simulink cache and code generation folders outside the repo (issue #95).
set_cache_folders(fileparts(mfilename("fullpath")));
