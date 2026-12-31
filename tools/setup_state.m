function S = setup_state(m, D)
%SETUP_STATE What the next Run of the open model m flies (issue #405).
%   S = setup_state(m, D): D from tools/setup_description.m. Fields, each a struct with one value per name:
%     mission  flight: a case of config/scenario/first_flight_cases.m or a mission of tools/mission_names.m
%              own: [] or the struct of that mission with the changes of the window (tools/settings_choose.m)
%     vehicle  as D.vehicle.defaults
%     gains    every parameter of the controller and MPC_THR_HOVER
%     levels   one enumeration member per part (tools/settings_now.m)
%     wanted   the levels that were asked for; a mission may fly with others (tools/setup_apply.m). Here the same as levels.
%   It only reads the model workspace.
    [levels, flight] = settings_now(m);
    vehicle = D.vehicle.defaults;
    applied = vehicle_state(m);
    if ~isempty(applied)
        for name = string(fieldnames(applied.values))'
            if isfield(vehicle, name), vehicle.(name) = applied.values.(name); end
        end
    end
    k = getVariable(get_param(m, "ModelWorkspace"), "k").Value.(D.controller.place);
    for name = string(fieldnames(D.defaults.gains))', gains.(name) = k.(name); end
    own = [];
    workspace = get_param(m, "ModelWorkspace");
    if hasVariable(workspace, "own_mission"), own = getVariable(workspace, "own_mission"); end
    levels = orderfields(levels, D.defaults.levels);
    S = struct("mission", struct("flight", string(flight), "own", own), "vehicle", vehicle, "gains", gains, "levels", levels, "wanted", levels);
end
