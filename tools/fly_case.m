function flight = fly_case(name)
%FLY_CASE Fly one case of config/scenario/first_flight_cases.m on the model (project shortcuts, issue #102).
%   flight = fly_case(name) returns a struct: name, log (tools/run_flight.m), p_rotor (rotor geometry for viz.replay3d), p and k
%   (what the flight was flown with) and time (when it ended). tools/latest_flight.m reads it (#358).
%   flight = fly_case() asks for the case in a dialog; flight is [] when the dialog is cancelled.
%   All parameter values come from config/ (ADR-0006 D51). Error id: fly_case:name.
    arguments
        name (1, 1) string = ""
    end
    root = string(fileparts(fileparts(mfilename("fullpath"))));
    originalPath = path;
    restorePath = onCleanup(@() path(originalPath));
    addpath(fullfile(root, "src"), genpath(fullfile(root, "config")));
    cases = first_flight_cases();
    names = [cases.name];
    if nargin < 1
        chosen = listdlg("ListString", cellstr(names), "SelectionMode", "single", "Name", "Fly a case", ...
            "PromptString", "Case:", "ListSize", [260 200]);
        if isempty(chosen)
            flight = [];
            return
        end
        name = names(chosen);
    elseif ~ismember(name, names)
        error("fly_case:name", "No case %s. Cases: %s.", name, join(names, ", "));
    end
    c = cases(names == name);
    fprintf("Flying %s (%g s of flight)...\n", c.name, c.duration_s);
    [log, flown] = run_flight(case_config(c));
    fprintf("Done in %.0f s.\n", log.sim_time_s);
    flight = struct("name", c.name, "log", log, "p_rotor", log.p_rotor, "p", flown.p, "k", flown.k, "time", datetime("now"));
end
