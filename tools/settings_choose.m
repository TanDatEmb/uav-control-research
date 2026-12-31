function settings_choose(m, name, levels, own)
%SETTINGS_CHOOSE Put a flight and the model levels into the open model (issue #201); the block settings calls it.
%   settings_choose(m, name, levels): name is a case of config/scenario/first_flight_cases.m or a
%   mission of tools/mission_names.m, levels a struct with one enum
%   member per part (tools/variant_sets.m). p, ic and k come from models.firstFlightSetup, so the next run is the one of
%   tools/run_flight.m with cfg.levels. The selector of each Variant Subsystem takes the level in p (ADR-0006 D77 rule 5).
%   A mission that names levels itself (config/scenario/mission_wind.m) flies with those in place of the chosen ones.
%   settings_choose(m, name, levels, own) flies the struct own (tools/mission_config.m) in place of the file of the mission name: the
%   mission name with the changes of the window Flight setup (tools/setup_window.m). It stays in the model workspace as
%   own_mission. Without own, choosing the mission that is already there keeps its changes; own = [] gives the file.
%   Gains changed in the open model (tools/tuning_panel.m, monitor sliders) stay, unless the flight names its own.
%   A choice that fails leaves the model as it was. The choice lives in the open model and the open dictionary: no file is written, and the model is not marked as changed.
%   Error ids: settings_choose:running (stop the run first), settings_choose:name, mission:order (takeoff first, nothing after a landing), loop:config.
    m = string(m);
    name = string(name);
    if string(get_param(m, "SimulationStatus")) ~= "stopped" || string(get_param(m, "FastRestart")) == "on"
        error("settings_choose:running", "Stop the simulation and switch Fast Restart off first.");
    end
    root = string(fileparts(fileparts(mfilename("fullpath"))));
    originalPath = path;
    restorePath = onCleanup(@() path(originalPath));
    addpath(genpath(fullfile(root, "config")));
    [~, flight] = settings_now(m);
    workspace = get_param(m, "ModelWorkspace");
    ownBefore = [];
    if hasVariable(workspace, "own_mission"), ownBefore = getVariable(workspace, "own_mission"); end
    if nargin < 4
        own = [];
        if name == flight, own = ownBefore; end
    end
    cases = first_flight_cases();
    c = cases([cases.name] == name);
    if any(name == mission_names())
        mission = own;
        if isempty(mission), mission = feval(name); end
        mission_check_order(mission_plan(mission).steps);
        cfg = mission_config(mission);
    elseif isempty(c)
        error("settings_choose:name", "No flight %s. Flights: %s.", name, join([cases.name, mission_names()], ", "));
    else
        cfg = case_config(c);
        own = [];
    end
    notes = strings(1, 0);
    if isfield(cfg, "levels")
        for part = string(fieldnames(cfg.levels))'
            if isfield(levels, part) && levels.(part) ~= cfg.levels.(part)
                notes(end + 1) = sprintf("%s flies with %s = %s, not the chosen %s.\n", name, part, ...
                    string(cfg.levels.(part)), string(levels.(part))); %#ok<AGROW>
            end
            levels.(part) = cfg.levels.(part);
        end
    end
    cfg.levels = levels;
    present = getVariable(get_param(m, "ModelWorkspace"), "k").Value.gains;
    if ~isfield(cfg, "gains"), cfg.gains = rmfield(present, "MPC_THR_HOVER"); end   % gains changed in the open model stay; the hover thrust belongs to the profile
    cfg = vehicle_cfg(cfg, vehicle_state(m));   % the vehicle of the panel, if one was applied (#355)
    [p, ic, ~, k] = models.firstFlightSetup(cfg);   % checks everything before the model changes
    if (p.environment.level.wind == env.WindModel.dryden || any(p.environment.wind_ned_m_s)) && p.propulsion.level.propeller == ...
            propulsion.PropellerModel.gzHover && p.body_aero_params.level.body_aero == aero.BodyAeroModel.none
        notes(end + 1) = sprintf("The wind does not act on the vehicle: propeller gzHover and body_aero none have no drag.\n");
    end
    dirty = get_param(m, "Dirty");
    previous = warning("off", "SimulinkHMI:errors:NonExistantBoundVariable");   % a flight without waypoints has no offset sliders
    restoreWarning = onCleanup(@() warning(previous));
    before = struct("p", model_p(m), "ic", models.tunable(getVariable(workspace, "ic").Value), ...
        "k", models.tunable(getVariable(workspace, "k").Value), "chosen_flight", flight, "own_mission", ownBefore);
    try
        fill(m, struct("p", p, "ic", models.tunableIc(ic), "k", models.tunable(k), "chosen_flight", name, "own_mission", own));
    catch cause
        try fill(m, before); catch, end   % the first error is the one to show; InitFcn makes the selectors follow p again
        set_param(m, "Dirty", dirty);
        rethrow(cause);
    end
    fprintf("%s", notes);   % after the choice is made, not for one that failed
    set_param(m, "Dirty", dirty);
end

function fill(m, values)
    workspace = get_param(m, "ModelWorkspace");
    settings_follow(values.p);
    values.p_mode = models.pMode(values.p);
    values.p = models.tunable(values.p);
    if isempty(values.own_mission)
        if hasVariable(workspace, "own_mission"), clear(workspace, "own_mission"); end
        values = rmfield(values, "own_mission");
    end
    for name = string(fieldnames(values))', assignin(workspace, name, values.(name)); end
    canvas_values(m);
end
