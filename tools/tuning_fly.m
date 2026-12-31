function log = tuning_fly(m, d, mission, gains)
%TUNING_FLY Fly a mission on the open model with the given gains (issue #356).
%   log = tuning_fly(m, d, mission, gains): mission is a struct or the name of a file config/scenario/mission_*.m, gains a struct with
%   all parameters, d the description of the controller (tools/px4_tuning.m). It flies with the model levels of the open model, except
%   those that the mission names, and with d.flight. The open model keeps its own values. log is that of tools/run_flight.m.
%   Error ids: tuning:running (stop the run first), and those of run_flight.
    if string(get_param(m, "FastRestart")) == "on", error("tuning:running", "Stop the flight and switch Fast Restart off first."); end
    if string(get_param(m, "SimulationStatus")) ~= "stopped", error("tuning:running", "Stop the flight first."); end
    originalPath = path;
    restorePath = onCleanup(@() path(originalPath));
    addpath(genpath(fullfile(fileparts(fileparts(mfilename("fullpath"))), "config")));
    if ~isstruct(mission), mission = feval(mission); end
    cfg = mission_config(mission);
    for name = string(fieldnames(d.flight))', cfg.(name) = d.flight.(name); end
    levels = settings_now(m);
    if isfield(cfg, "levels")
        for part = string(fieldnames(cfg.levels))', levels.(part) = cfg.levels.(part); end   % as tools/settings_choose.m does
    end
    cfg.levels = levels;
    cfg.gains = gains;
    cfg = vehicle_cfg(cfg, vehicle_state(m));   % the vehicle applied to the model, if any (trial: the Fly step flies it)
    dirty = get_param(m, "Dirty");
    own = {"StartFcn", get_param(m, "StartFcn"), "StopFcn", get_param(m, "StopFcn")};   % those of the 3D view wait for its own run
    restoreModel = onCleanup(@() set_param(m, own{:}, "Dirty", dirty));
    set_param(m, "StartFcn", "tuning_progress(""flying"")", "StopFcn", "");   % StartFcn runs after the build
    set_param(m, "Dirty", dirty);
    log = run_flight(cfg, m);
end
