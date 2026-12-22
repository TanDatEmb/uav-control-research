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
        restoreFolders(root);
        previous = root;
        return
    end
    root = canonical(string(root));
    target = string(getenv("UCR_CACHE_DIR"));
    if strlength(target) == 0
        base = string(getenv("XDG_CACHE_HOME"));
        if strlength(base) == 0
            home = string(getenv("HOME"));
            if strlength(home) == 0
                error("set_cache_folders:noHome", "Set UCR_CACHE_DIR, XDG_CACHE_HOME or HOME.");
            end
            base = fullfile(home, ".cache");
        end
        target = fullfile(base, "uav-control-research", version("-release"));
    end
    target = resolve(target);   % symbolic links resolved before anything is created
    if isInside(target, root)
        error("set_cache_folders:insideRepo", "Cache folder %s is inside the repo %s.", target, root);
    end
    previous = struct("CacheFolder", Simulink.fileGenControl("get", "CacheFolder"), ...
        "CodeGenFolder", Simulink.fileGenControl("get", "CodeGenFolder"));
    if ~isfolder(target)
        mkdir(target);
    end
    real = canonical(target);   % defence in depth: the created folder is checked again
    if isInside(real, root)
        error("set_cache_folders:insideRepo", "Cache folder %s resolves to %s, inside the repo %s.", ...
            target, real, root);
    end
    restoreFolders(struct("CacheFolder", real, "CodeGenFolder", real));
end

function restoreFolders(folders)
    Simulink.fileGenControl("set", "CacheFolder", folders.CacheFolder, "CodeGenFolder", folders.CodeGenFolder, ...
        "createDir", true);
end

function p = resolve(p)
    % Absolute path, resolved from left to right: every existing folder is made canonical (links followed) before
    % a following .. or name is applied. The tail that does not exist yet is taken as written.
    if ~startsWith(p, filesep)
        p = fullfile(string(pwd), p);
    end
    current = string(filesep);
    exists = true;
    for part = reshape(split(p, filesep), 1, [])
        if part == "" || part == "."
            continue
        elseif part == ".."
            current = string(fileparts(current));
            if current == "", current = string(filesep); end
        else
            current = fullfile(current, part);
            exists = exists && isfolder(current);
            if exists
                current = canonical(current);
            end
        end
    end
    p = current;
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
