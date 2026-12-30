function vehicle_apply(m, state)
%VEHICLE_APPLY Put a vehicle configuration into the open model before a flight (issue #355).
%   vehicle_apply(m, state): state has name (text), values (as tools/vehicle_description.m defaults), follow (the controller's hover
%   thrust follows the vehicle) and apply_yaw (MC_YAWRATE_K for the tilt). The model takes the values like a flight or a level of
%   tools/settings_choose.m: p, ic and k are made again from the chosen flight with the vehicle, and no build follows (ADR-0006 D52).
%   Tools that fly the model (tools/run_flight.m) read the same state, so the next run uses it. No file is written, config/ is not
%   changed, and the model is not marked as changed. A value that is not valid, or a call during a run, changes nothing.
%   state = [] takes the vehicle back to config/. Error ids: vehicle_apply:running, vehicle_apply:invalid, vehicle_apply:name.
    m = string(m);
    if string(get_param(m, "SimulationStatus")) ~= "stopped" || string(get_param(m, "FastRestart")) == "on"
        error("vehicle_apply:running", "Stop the simulation and switch Fast Restart off first.");
    end
    if ~isempty(state)
        name = string(state.name);
        if ~isscalar(name) || ismissing(name) || strip(name) == ""
            error("vehicle_apply:name", "The configuration needs a name.");
        end
        state.name = strip(name);
        try
            [levels, ~] = settings_now(m);
            vehicle_cfg(struct("levels", levels), state);   % the values are checked before the model is touched
        catch cause
            error("vehicle_apply:invalid", "%s", cause.message);
        end
    end
    workspace = get_param(m, "ModelWorkspace");
    dirty = get_param(m, "Dirty");
    restoreDirty = onCleanup(@() set_param(m, "Dirty", dirty));
    previous = vehicle_state(m);
    store(workspace, state);
    try
        [levels, flight] = settings_now(m);
        settings_choose(m, flight, levels);
    catch cause
        store(workspace, previous);
        if startsWith(string(cause.identifier), "vehicle_cfg:"), error("vehicle_apply:invalid", "%s", cause.message); end
        rethrow(cause);
    end
end

function store(workspace, state)
    if isempty(state)
        if hasVariable(workspace, "vehicle_config"), clear(workspace, "vehicle_config"); end
    else
        assignin(workspace, "vehicle_config", state);
    end
end
