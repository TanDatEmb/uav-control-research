function [p, ic, cfg, k] = firstFlightSetup(cfg)
%FIRSTFLIGHTSETUP models.loopSetup with the config folders on the path only for the call (issue #56).
%   [p, ic, cfg, k] = models.firstFlightSetup() sets up the default first-flight scenario: the cfg of
%   tests/loopFirstFlightTest.m (config/scenario_first_flight.m, x500_corrected, disarmed at rest on the ground).
%   The model workspace of models/uav_first_flight.slx runs this when the model loads, so the model opens and runs
%   with the project open and nothing else. [p, ic, cfg, k] = models.firstFlightSetup(cfg) sets up the given run_loop
%   cfg (tools/run_flight.m). The caller's path is restored afterwards.
    root = fileparts(fileparts(fileparts(mfilename("fullpath"))));
    origPath = path;
    restorePath = onCleanup(@() path(origPath));
    for folder = ["vehicle", "alloc", "ctrl", "estimator", "profiles", "env", "power", ""]
        addpath(fullfile(root, "config", folder));
    end
    if nargin < 1
        sc = scenario_first_flight().scenario_first_flight;
        x0 = plant.groundRestState(rigid_body_params().rigid_body_params, ground_contact_params().ground_contact_params);
        cfg = struct("duration_s", sc.duration_s, "profile", "x500_corrected", "initial_state", x0, ...
            "thrust_sp", zeros(3, 1), "attitude_control", true, "position_control", true, "flight_sequence", sc);
    end
    [p, ic, cfg, k] = models.loopSetup(cfg);
    clear restorePath
end
