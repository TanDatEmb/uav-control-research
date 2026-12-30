function file = pack_build_files(folder)
%PACK_BUILD_FILES Zip the build files of this commit, so that the first flight of another user builds nothing (issue #380).
%   file = pack_build_files(folder) flies a waypoint flight, a start in the air and a mission in an empty cache folder and
%   zips what Simulink built: folder/build_files_R<release>_<computer>_<commit>.zip, to attach to a release. It takes about 6 minutes.
%   The files hold for one MATLAB release and one operating system. The working tree must be clean and no model open.
%   See tools/install_build_files.m. Error ids: pack_build_files:dirty, pack_build_files:open.
    arguments
        folder (1, 1) string {mustBeFolder}
    end
    root = string(fileparts(fileparts(mfilename("fullpath"))));
    if git(root, "status --porcelain") ~= "", error("pack_build_files:dirty", "Commit or stash the changes in %s first.", root); end
    if ~isempty(find_system("SearchDepth", 0, "Type", "block_diagram", "BlockDiagramType", "model"))
        error("pack_build_files:open", "Close all models first.");
    end
    originalPath = path;
    restorePath = onCleanup(@() path(originalPath));
    addpath(fullfile(root, "src"), fullfile(root, "tools"), genpath(fullfile(root, "config")));
    cache = string(tempname); mkdir(cache);
    before = Simulink.fileGenControl("getConfig");
    restoreCache = onCleanup(@() leave(before, cache));
    Simulink.fileGenControl("set", "CacheFolder", cache, "CodeGenFolder", cache);
    [~, ~, waypoints] = models.firstFlightSetup();
    air = struct("duration_s", 1, "seed", 1, "profile", waypoints.profile, "initial_state", [0; 0; -10; zeros(3, 1); 1; zeros(6, 1)], ...
        "attitude_control", true, "thrust_sp", [0; 0; -0.5], "position_control", true, "position_sp_times_s", 0, "position_sp", [0; 0; -10]);
    for cfg = {waypoints, air, mission_config(mission_step_responses())}
        run_flight(cfg{1});
    end
    commit = git(root, "rev-parse HEAD");
    about = struct("release", version("-release"), "computer", computer, "commit", commit);
    writelines(jsonencode(about), fullfile(cache, "build_files.json"));
    file = fullfile(folder, "build_files_R" + about.release + "_" + about.computer + "_" + extractBefore(commit, 8) + ".zip");
    zip(file, ["slprj", "build_files.json"], cache);
end

function leave(before, cache)
    bdclose("all");
    Simulink.fileGenControl("setConfig", "config", before);
    rmdir(cache, "s");
end

function out = git(root, args)
    [status, out] = system(sprintf('git -C "%s" %s', root, args));
    out = strip(string(out));
    if status ~= 0, error("pack_build_files:git", "git %s: %s", args, out); end
end
