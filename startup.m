% MATLAB runs this when started in the repo root, including `matlab -batch "check"`.
try
    openProject(fileparts(mfilename("fullpath")));
    % Simulink cache and code generation folders outside the repo (issue #95).
    set_cache_folders(fileparts(mfilename("fullpath")));
catch err
    if ~isempty(matlab.project.rootProject)
        close(matlab.project.rootProject);   % no half-started session: check would skip the folders
    end
    rethrow(err);
end

% The project home page opens from the startup files of the project (tools/shortcuts/home_at_project_start.m), so it also opens
% when the project is opened in a running MATLAB (#321).
