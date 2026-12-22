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
