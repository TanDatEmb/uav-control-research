function levels = setup_flight_levels(choice, levels)
%SETUP_FLIGHT_LEVELS The model levels that a flight brings itself, in place of the chosen ones (issue #405).
%   own = setup_flight_levels(choice)             struct with one field per level that the mission names, empty for the other flights;
%                                                 choice is S.mission of tools/setup_state.m
%   levels = setup_flight_levels(choice, levels)  levels with those of the flight in them, as tools/settings_choose.m flies
    own = struct();
    mission = setup_mission(choice);
    if isfield(mission, "levels"), own = mission.levels; end
    if nargin < 2, levels = own; return, end
    for part = string(fieldnames(own))', levels.(part) = own.(part); end
end
