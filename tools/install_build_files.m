function added = install_build_files(file)
%INSTALL_BUILD_FILES Put the build files of a release into the cache folder, so that the first flight builds nothing (issue #380).
%   added = install_build_files(file) reads a zip of tools/pack_build_files.m and returns the number of files it added to the cache
%   folder of the open project (tools/set_cache_folders.m). A file that is there already is never changed.
%   Nothing has to match the commit: Simulink compares each file with the block and the functions it calls, and builds a changed
%   block again (it may replace the file). The zip must be of this MATLAB release and operating system.
%   Install only files of a release of this repository: they are run as code.
%   Error ids: install_build_files:noCache, install_build_files:notAPack, install_build_files:otherMatlab.
    arguments
        file (1, 1) string {mustBeFile}
    end
    to = string(Simulink.fileGenControl("get", "CacheFolder"));
    if to == "" || to == string(pwd), error("install_build_files:noCache", "Open the project first: it sets the cache folder."); end
    from = string(tempname); mkdir(from);
    clean = onCleanup(@() rmdir(from, "s"));
    unzip(file, from);
    list = fullfile(from, "build_files.json");
    if ~isfile(list), error("install_build_files:notAPack", "%s holds no build files of tools/pack_build_files.m.", file); end
    about = jsondecode(fileread(list));
    if ~isstruct(about) || ~all(isfield(about, ["release", "computer"]))
        error("install_build_files:notAPack", "%s holds no build files of tools/pack_build_files.m.", file);
    end
    if about.release ~= string(version("-release")) || about.computer ~= string(computer)
        error("install_build_files:otherMatlab", "The build files are for R%s on %s, this is R%s on %s. The first flight builds its own.", ...
            about.release, about.computer, version("-release"), computer);
    end
    found = dir(fullfile(from, "slprj", "**", "*"));
    found = found(~[found.isdir]);
    added = 0;
    for i = 1:numel(found)
        source = string(fullfile(found(i).folder, found(i).name));
        target = fullfile(to, extractAfter(source, strlength(from) + 1));
        if isfile(target), continue, end
        if ~isfolder(fileparts(target)), mkdir(fileparts(target)); end
        copyfile(source, target);
        added = added + 1;
    end
end
