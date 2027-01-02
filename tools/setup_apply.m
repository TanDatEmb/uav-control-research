function setup_apply(m, D, S)
%SETUP_APPLY Put a state of the window Flight setup into the open model, so that the next Run flies it (issue #405).
%   setup_apply(m, D, S): D from tools/setup_description.m, S as tools/setup_state.m returns it. The gains also act during a run
%   (tools/tuning_apply.m); flight, vehicle and levels need a stopped model. The levels taken are S.wanted, and a mission that names
%   levels flies with its own (tools/settings_choose.m). No file is written and the model is not marked as changed. If anything is
%   refused, the model is as before and the error says why: vehicle_cfg:*, settings_choose:*, tuning:*, setup:limit.
    now = setup_state(m, D);
    setup_check_vehicle(D, S.vehicle);
    if isequal(S.vehicle, now.vehicle) && isequaln(S.mission, now.mission) && isequal(setup_flight_levels(S.mission, S.wanted), now.levels)
        tuning_apply(m, D.controller, S.gains);
        return
    end
    workspace = get_param(m, "ModelWorkspace");
    before = vehicle_state(m);
    vehicle = [];
    if ~isequal(S.vehicle, D.vehicle.defaults)
        vehicle = struct("name", setup_set_name(D, "vehicle", S.vehicle), "values", S.vehicle, "follow", false, "apply_yaw", false);
    end
    dirty = get_param(m, "Dirty");
    restoreDirty = onCleanup(@() set_param(m, "Dirty", dirty));
    chosen = false;
    try
        store(workspace, vehicle);
        settings_choose(m, S.mission.flight, S.wanted, S.mission.own);   % makes p, ic and k again with this vehicle
        chosen = true;
        tuning_apply(m, D.controller, S.gains);           % the hover thrust too, which settings_choose takes from the profile
    catch cause
        store(workspace, before);
        if chosen   % the gains were refused after the rest was taken
            settings_choose(m, now.mission.flight, now.levels, now.mission.own);
            tuning_apply(m, D.controller, now.gains);
        end
        rethrow(cause);
    end
end

function store(workspace, vehicle)
    if ~isempty(vehicle)
        assignin(workspace, "vehicle_config", vehicle);
    elseif hasVariable(workspace, "vehicle_config")
        clear(workspace, "vehicle_config");
    end
end
