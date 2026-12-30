classdef caseConfigTiltTest < matlab.unittest.TestCase
    % tools/case_config.m with motor tilt (issue #361): the hover thrust carries the weight with tilted motors, and without tilt the cfg is
    % bit for bit the one of before.

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tools", "config/scenario", "config/vehicle", "config/alloc", "config/ctrl", "config/estimator", ...
                    "config/profiles", "config/env", "config/power", "config"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function noTiltGivesTheSameCfg(testCase)
            for c = first_flight_cases()
                testCase.verifyEqual(case_config(c, 0), case_config(c), c.name);
                testCase.verifyEqual(case_config(c, zeros(1, 4)), case_config(c), c.name);
                testCase.verifyFalse(isfield(case_config(c), "motor_tilt_deg"), c.name);
            end
        end

        function tiltedMotorsAskForMoreThrustAndSetTheTilt(testCase)
            list = first_flight_cases();
            hover = list(string({list.name}) == "trim_hover");
            upright = case_config(hover);
            tilted = case_config(hover, 3);
            testCase.verifyEqual(tilted.motor_tilt_deg, 3);
            testCase.verifyLessThan(tilted.thrust_sp(3), upright.thrust_sp(3), "NED: more thrust is more negative");
            ratio = tilted.thrust_sp(3) / upright.thrust_sp(3);
            testCase.verifyGreaterThan(ratio, 1.002, "the lift is 0.14 % lower, the command asks 0.2 to 0.4 % more");
            testCase.verifyLessThan(ratio, 1.004);
            full = list(string({list.name}) == "first_flight");
            testCase.verifyEqual(case_config(full, 3).motor_tilt_deg, 3);
        end

        function badTiltIsRefused(testCase)
            list = first_flight_cases();
            for bad = {-1, 5.1, NaN, [1 1 1 1], [], "3", [1; 1]}
                testCase.verifyError(@() case_config(list(1), bad{1}), "run_campaign:cases");
            end
        end

        function hoverStaysPutWithTiltedMotors(testCase)
            % 5 s, with the thrust of an upright vehicle the vehicle would sink about 0.17 m (0.5 (1 - cos 3 deg) g t^2).
            list = first_flight_cases();
            hover = list(string({list.name}) == "trim_hover");
            hover.duration_s = 5;
            cfg = case_config(hover, 3);
            log = run_loop(cfg);
            drift = max(vecnorm(log.state(:, 1:3) - log.state(1, 1:3), 2, 2));
            testCase.verifyLessThan(drift, 1e-3, "m, the limit of FF-21");
        end
    end
end
