function path = pagePath(path, to)
%PAGEPATH Place of a block in the frozen model for its place in the schedule table (ADR-0006 D78, D80).
%   path = models.pagePath(path) takes strings with places as models.firstFlightSchedule writes them, for example
%   "vehicle/g0/rigid_body", and returns them with the page names of models/uav_first_flight.slx on this branch,
%   "vehicle/physics/rigid_body". A model name in front, a port number behind and several places separated by blanks may
%   stay in the string. models.pagePath(path, "table") goes the other way. The table keeps g0 to g3, so a merge from main brings its rows unchanged.
    pages = ["scenario/g0", "scenario/push_events"; "scenario/g1", "scenario/clock_and_wind_noise"; ...
        "vehicle/g0", "vehicle/physics"; "vehicle/g1", "vehicle/wind_and_truth"; ...
        "flight_stack/g1", "flight_stack/rate_loop"; "flight_stack/g2", "flight_stack/attitude_loop"; ...
        "flight_stack/g3", "flight_stack/position_loop"];
    if nargin > 1 && to == "table", pages = pages(:, [2 1]); end
    path = regexprep(path, "(?<=^|[/ ])" + pages(:, 1)' + "(?=$|[/ ])", pages(:, 2)');
end
