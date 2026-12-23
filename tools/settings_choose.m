function settings_choose(m, name, levels)
%SETTINGS_CHOOSE Put a flight and the model levels into the open model (issue #201); the block settings calls it.
%   settings_choose(m, name, levels): name is a case of config/scenario/first_flight_cases.m, levels a struct with one enum
%   member per part (tools/variant_sets.m). p, ic and k come from models.firstFlightSetup, so the next run is the one of
%   tools/run_flight.m with cfg.levels. The selector of each Variant Subsystem takes the level in p (ADR-0006 D77 rule 5).
%   The choice lives in the open model and the open dictionary: no file is written, and the model is not marked as changed.
%   Error ids: settings_choose:running (stop the run first), settings_choose:name, loop:config.
    m = string(m);
    if string(get_param(m, "SimulationStatus")) ~= "stopped" || string(get_param(m, "FastRestart")) == "on"
        error("settings_choose:running", "Stop the simulation and switch Fast Restart off first.");
    end
    root = string(fileparts(fileparts(mfilename("fullpath"))));
    originalPath = path;
    restorePath = onCleanup(@() path(originalPath));
    addpath(genpath(fullfile(root, "config")));
    cases = first_flight_cases();
    c = cases([cases.name] == name);
    if isempty(c), error("settings_choose:name", "No flight %s. Flights: %s.", name, join([cases.name], ", ")); end
    cfg = case_config(c);
    cfg.levels = levels;
    [p, ic, ~, k] = models.firstFlightSetup(cfg);   % checks everything before the model changes
    dirty = get_param(m, "Dirty");
    workspace = get_param(m, "ModelWorkspace");
    previous = warning("off", "SimulinkHMI:errors:NonExistantBoundVariable");   % a flight without waypoints has no offset sliders
    restoreWarning = onCleanup(@() warning(previous));
    assignin(workspace, "p", p);
    assignin(workspace, "ic", models.tunableIc(ic));
    assignin(workspace, "k", models.tunable(k));
    assignin(workspace, "chosen_flight", name);
    settings_follow(p);
    canvas_values(m);
    set_param(m, "Dirty", dirty);
end
