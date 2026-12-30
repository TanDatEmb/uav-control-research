classdef loopTunedTiltSetupTest < matlab.unittest.TestCase
    % Setup config/ctrl/tuned_setup_lag_35ms_tilt_3deg.m (issues #361, #359): the cfg fields that load together, the yaw gain of
    % the tilt, and a heading step that keeps the motors off their limits.

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tools", "config/vehicle", "config/alloc", "config/ctrl", "config/estimator", "config/profiles", ...
                    "config/env", "config/power", "config/px4"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function holdsTheTunedGainsAndTheYawGainOfItsTilt(testCase)
            setup = tuned_setup_lag_35ms_tilt_3deg().tuned_setup_lag_35ms_tilt_3deg;
            tuned = tuned_gains_lag_35ms().tuned_gains_lag_35ms;
            testCase.verifyEqual(sort(string(fieldnames(setup))), ["gains"; "motor_params"; "motor_tilt_deg"]);
            testCase.verifyEqual(setup.motor_tilt_deg, 3);
            testCase.verifyEqual(setup.motor_params, "motor_params_lag_35ms");
            testCase.verifyEqual(rmfield(setup.gains, "MC_YAWRATE_K"), tuned, "only the yaw gain is added to the 0 deg set");
            px4_check_params(setup.gains);
            cfg = struct("duration_s", 0.01, "profile", "x500_corrected", "initial_state", [0; 0; -10; 0; 0; 0; 1; 0; 0; 0; 0; 0; 0], "thrust_sp", [0; 0; -0.5963]);   % the profile the 0.5545 is for
            for name = string(fieldnames(setup))', cfg.(name) = setup.(name); end
            [~, ~, ~, k] = models.loopSetup(cfg);
            testCase.verifyEqual(k.gains.MC_YAWRATE_K, setup.gains.MC_YAWRATE_K, "loaded as a whole");
            cfg.gains = struct();   % the gain that the tilt suggests is that of the PX4 default K
            [p, ~, ~, k] = models.loopSetup(cfg);
            suggested = alloc.yawGainForTilt(p.alloc) * k.gains.MC_YAWRATE_K;
            testCase.verifyEqual(setup.gains.MC_YAWRATE_K, suggested, "AbsTol", 5e-5, "the suggested gain of 3 deg on x500_corrected, to four digits");
        end

        function headingStepOf90DegKeepsTheMotorsOffTheirLimits(testCase)
            % From hover at 10 m, as loopTunedGainsTest: heading 90 deg at once, rate limit 50 deg/s. The 0 deg set has about 0.01 of room
            % in the motors here, the tilt about 0.19 (flights of #359).
            setup = tuned_setup_lag_35ms_tilt_3deg().tuned_setup_lag_35ms_tilt_3deg;
            start = [0; 0; -10];
            cfg = struct("duration_s", 11, "initial_state", [start; 0; 0; 0; 1; 0; 0; 0; 0; 0; 0], ...
                "thrust_sp", [0; 0; -x500_corrected().x500_corrected.MPC_THR_HOVER], "attitude_control", true, "position_control", true, ...
                "yaw_sp", frames.degToRad(90), "position_sp", start);
            for name = string(fieldnames(setup))', cfg.(name) = setup.(name); end
            log = run_loop(cfg);
            command = log.control;
            testCase.assertTrue(~isempty(command) && all(isfinite(command), "all") && all(isfinite(log.state), "all"), "finite for the whole flight");
            testCase.verifyGreaterThan(min(command, [], "all"), 0.1, "room to the lower limit");
            testCase.verifyLessThan(max(command, [], "all"), 0.9, "room to the upper limit");
            euler = frames.quatToEuler(log.state(:, 7:10)');
            tail = log.time_s >= log.time_s(end) - 2;
            testCase.verifyEqual(euler(3, tail), repmat(frames.degToRad(90), 1, nnz(tail)), "AbsTol", 0.02, "at the heading for the last 2 s");
            testCase.verifyLessThan(max(abs(log.state(:, 13))), frames.degToRad(55), "yaw rate stays at the limit of 50 deg/s");
            testCase.verifyGreaterThan(max(abs(log.state(:, 13))), frames.degToRad(40), "and reaches it: the tilt is asked for its full torque");
            testCase.verifyEqual(log.state(tail, 3), repmat(start(3), nnz(tail), 1), "AbsTol", 0.2, "height held");
        end
    end
end
