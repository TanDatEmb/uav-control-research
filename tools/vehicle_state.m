function state = vehicle_state(m)
%VEHICLE_STATE The vehicle configuration applied to the open model m, or [] (issue #355).
%   state = vehicle_state(m): struct with name (text), values (as tools/vehicle_description.m defaults), follow and apply_yaw (logical).
%   It is the model workspace variable vehicle_config, put there by tools/vehicle_apply.m; a model that is not loaded gives [].
    state = [];
    m = char(m);
    if ~bdIsLoaded(m), return, end
    workspace = get_param(m, "ModelWorkspace");
    if hasVariable(workspace, "vehicle_config"), state = getVariable(workspace, "vehicle_config"); end
end
