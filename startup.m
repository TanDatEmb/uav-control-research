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

% Desktop start only: the project home page and the model (issue #250). matlab -batch and check open nothing. Switch it off
% with open_project_home("off") or the shortcut "Home at start on/off". A failure here must not undo the project start.
if usejava("desktop") && ~batchStartupOptionUsed
    try
        addpath(fullfile(fileparts(mfilename("fullpath")), "tools"));
        open_project_home("startup");
    catch err
        warning("startup:home", "The project home did not open: %s", err.message);
    end
end
