function previous = set_cache_folders(root)
%SET_CACHE_FOLDERS Point the Simulink cache and code generation folders outside the repo (issue #95).
%   previous = set_cache_folders(root) sets Simulink.fileGenControl CacheFolder and CodeGenFolder to
%       $UCR_CACHE_DIR                                  if set and non-empty, else
%       <XDG_CACHE_HOME or ~/.cache>/uav-control-research/<version('-release')>
%   and creates the folder. A new MATLAB session with the same folder reuses compiled model artifacts, and slprj/
%   and *.slxc stay out of the repo. root is the repo root: a folder at or below it is rejected with the error id
%   set_cache_folders:insideRepo, before anything is created or changed (a symbolic link is resolved).
%   previous holds the folders found before (fields CacheFolder, CodeGenFolder). set_cache_folders(previous)
%   puts them back.
    if isstruct(root)
        Simulink.fileGenControl("set", "CacheFolder", root.CacheFolder, "CodeGenFolder", root.CodeGenFolder, ...
            "createDir", true);
        return
    end
    root = canonical(string(root));
    target = string(getenv("UCR_CACHE_DIR"));
    if strlength(target) == 0
        base = string(getenv("XDG_CACHE_HOME"));
        if strlength(base) == 0
            base = fullfile(string(getenv("HOME")), ".cache");
        end
        target = fullfile(base, "uav-control-research", version("-release"));
    end
    target = absolute(target);
    if isInside(target, root)
        error("set_cache_folders:insideRepo", "Cache folder %s is inside the repo %s.", target, root);
    end
    previous = struct("CacheFolder", Simulink.fileGenControl("get", "CacheFolder"), ...
        "CodeGenFolder", Simulink.fileGenControl("get", "CodeGenFolder"));
    if ~isfolder(target)
        mkdir(target);
    end
    real = canonical(target);   % a link below the repo shows only now
    if isInside(real, root)
        error("set_cache_folders:insideRepo", "Cache folder %s resolves to %s, inside the repo %s.", ...
            target, real, root);
    end
    Simulink.fileGenControl("set", "CacheFolder", real, "CodeGenFolder", real, "createDir", true);
end

function p = absolute(p)
    % Relative to the current folder, with . and .. resolved (the folder need not exist yet).
    if ~startsWith(p, filesep)
        p = fullfile(string(pwd), p);
    end
    parts = split(p, filesep);
    keep = strings(0, 1);
    for part = reshape(parts, 1, [])
        if part == ".."
            if ~isempty(keep), keep(end) = []; end
        elseif part ~= "." && part ~= ""
            keep(end+1) = part; %#ok<AGROW>
        end
    end
    p = filesep + strjoin(keep, filesep);
end

function p = canonical(p)
    % Real path of an existing folder (symbolic links resolved): the working folder after cd.
    start = pwd;
    back = onCleanup(@() cd(start));
    cd(p);
    p = string(pwd);
end

function tf = isInside(p, root)
    tf = p == root || startsWith(p, root + filesep);
end
