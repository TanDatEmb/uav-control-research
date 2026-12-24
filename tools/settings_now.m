function [levels, flight] = settings_now(m)
%SETTINGS_NOW Levels and flight in the open model: one enum member per part, read from p, and the name of the case (issue #201).
    workspace = get_param(m, "ModelWorkspace");
    p = getVariable(workspace, "p");
    levels = struct();
    rows = unique([models.firstFlightSchedule().level]);
    for level = rows(rows ~= "")
        at = cellstr(split(level, "."));
        levels.(at{end}) = getfield(p, at{:});
    end
    flight = "first_flight";   % what models.firstFlightSetup without input sets up
    if hasVariable(workspace, "chosen_flight"), flight = getVariable(workspace, "chosen_flight"); end
end
