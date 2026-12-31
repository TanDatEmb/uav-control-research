function levels = setup_flight_levels(flight, levels)
%SETUP_FLIGHT_LEVELS The model levels that a flight brings itself, in place of the chosen ones (issue #405).
%   own = setup_flight_levels(flight)             struct with one field per level that the mission names, empty for the other flights
%   levels = setup_flight_levels(flight, levels)  levels with those of the flight in them, as tools/settings_choose.m flies
    own = struct();
    if any(flight == mission_names())
        mission = feval(flight);
        if isfield(mission, "levels"), own = mission.levels; end
    end
    if nargin < 2, levels = own; return, end
    for part = string(fieldnames(own))', levels.(part) = own.(part); end
end
