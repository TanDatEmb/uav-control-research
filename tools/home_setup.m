function [p, k] = home_setup()
%HOME_SETUP Parameters of the first-flight loop for the project home page (issue #250).
%   [p, k] = home_setup() puts src/, config/ and tools/ on the path for the session and returns the structural parameters p
%   and the tunable values k of models.loopSetup for the case first_flight of config/scenario/first_flight_cases.m.
%   Every value the page shows comes from here, so it follows config/. Error id: home:case.
    root = string(fileparts(fileparts(mfilename("fullpath"))));
    addpath(fullfile(root, "src"), genpath(fullfile(root, "config")), fullfile(root, "tools"), fullfile(root, "docs", "live", "experiments"));
    cases = first_flight_cases();
    c = cases([cases.name] == "first_flight");
    if isscalar(c) == false
        error("home:case", "config/scenario/first_flight_cases.m has no case first_flight.");
    end
    [p, ~, ~, k] = models.loopSetup(case_config(c));
    p.battery_params.initial_state_of_charge = k.initial_state_of_charge;   % the battery pages take one struct
end
