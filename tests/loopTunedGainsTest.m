classdef loopTunedGainsTest < matlab.unittest.TestCase
    % Gain set config/ctrl/tuned_gains_lag_35ms.m (issue #361): values inside the PX4 ranges, and steps in the closed loop
    % (tools/run_loop.m, motor lag 35 ms) that are not worse than with the PX4 defaults. No limits of its own: those are #357.

    properties (TestParameter)
        % axis 1 to 3: x, y, z NED in m; 4: heading in deg; 5: roll in deg, position loop open
        step = struct("north_1m", [1 1], "east_5m", [2 5], "up_0p5m", [3 -0.5], "heading_5deg", [4 5], "heading_90deg", [4 90], ...
            "heading_170deg", [4 170], "roll_10deg", [5 10])
    end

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
        function onlyChangedPx4ParametersInsideTheirRanges(testCase)
            % Ranges of the PX4 v1.18.0 parameter files (mc_rate_control, mc_att_control, mc_pos_control),
            % typed here; Inf: no upper limit there.
            range = struct("MC_ROLLRATE_P", [0.01 0.5], "MC_ROLLRATE_I", [0 Inf], "MC_ROLLRATE_D", [0 0.01], ...
                "MC_PITCHRATE_P", [0.01 0.6], "MC_PITCHRATE_I", [0 Inf], "MC_PITCHRATE_D", [0 Inf], "MC_YAWRATE_P", [0 0.6], ...
                "MC_YAWRATE_I", [0 Inf], "MC_YAWRATE_MAX", [0 1800], "MPC_YAWRAUTO_MAX", [5 360], "MC_YAW_TQ_CUTOFF", [0 10], "MC_ROLL_P", [0 12], "MC_PITCH_P", [0 12], ...
                "MPC_XY_VEL_P_ACC", [1.2 5], "MPC_XY_VEL_I_ACC", [0 60], "MPC_XY_VEL_D_ACC", [0.1 2], "MPC_Z_P", [0.1 1.5]);
            tuned = tuned_gains_lag_35ms().tuned_gains_lag_35ms;
            defaults = px4_default_gains().px4_default_gains;
            testCase.verifyEqual(sort(string(fieldnames(tuned))), sort(string(fieldnames(range))));
            for name = string(fieldnames(tuned))'
                testCase.verifyNotEqual(tuned.(name), defaults.(name), name + " is the PX4 default, leave it out");
                testCase.verifyGreaterThanOrEqual(tuned.(name), range.(name)(1), name);
                testCase.verifyLessThanOrEqual(tuned.(name), range.(name)(2), name);
            end
            testCase.verifyLessThanOrEqual(tuned.MPC_YAWRAUTO_MAX, tuned.MC_YAWRATE_MAX, "smoothed turns stay inside the rate limit");
            px4_check_params(tuned);   % errors on a name or value that this project does not support
        end

        function stepIsNotWorseThanWithThePx4Defaults(testCase, step)
            [old, ~] = loopTunedGainsTest.fly(step, struct());
            [new, command] = loopTunedGainsTest.fly(step, tuned_gains_lag_35ms().tuned_gains_lag_35ms);
            testCase.log(1, sprintf("overshoot %.2f -> %.2f %%, settling %.3f -> %.3f s, motor commands %.3f to %.3f", ...
                old.overshoot_pct, new.overshoot_pct, old.settle_s, new.settle_s, min(command, [], "all"), max(command, [], "all")));
            testCase.verifyEqual(new.steady_state, 1, "RelTol", 0.02, "arrives");
            testCase.assertTrue(isfinite(new.settle_s), "settles");
            testCase.assertTrue(~isempty(command) && all(isfinite(command), "all"), "armed for the whole flight");
            testCase.verifyLessThanOrEqual(new.overshoot_pct, max(old.overshoot_pct, 0.5), "overshoot; below 0.5 % it is no difference");
            testCase.verifyLessThanOrEqual(new.settle_s, old.settle_s, "settling time");
            if step(1) == 4   % the Owner's rule: a heading command must not drive the motors into their limits
                testCase.verifyGreaterThan(min(command, [], "all"), 0);
                testCase.verifyLessThan(max(command, [], "all"), 1);
            end
        end
    end

    methods (Static, Access = private)
        function [m, command] = fly(step, gains)
            % From hover at 10 m; the position setpoint steps at 1 s, while the vertical integrator still learns the hover thrust (15 mm,
            % config/scenario/first_flight_cases.m), so the small height step settles later than from a settled hover; the heading and roll at the start. The response is a share of the step.
            start = [0; 0; -10];
            target = start;
            cfg = struct("duration_s", 11, "initial_state", [start; 0; 0; 0; 1; 0; 0; 0; 0; 0; 0], ...
                "thrust_sp", [0; 0; -x500_corrected().x500_corrected.MPC_THR_HOVER], "attitude_control", true, "position_control", true, ...
                "gains", gains, "motor_params", "motor_params_lag_35ms");
            if step(1) == 5
                angle = frames.degToRad(step(2));
                cfg.duration_s = 4;   % as the roll_step case; the tilted vehicle sinks and is on the ground after about 12 s
                cfg.position_control = false;
                cfg.thrust_sp(3) = -0.5963;   % exact hover thrust (tests/loopAttitudeStepTest.m)
                cfg.attitude_sp_times_s = 0;
                cfg.attitude_sp_q = frames.quatFromRotationVector([angle; 0; 0]);
                log = run_loop(cfg);
                euler = frames.quatToEuler(log.state(:, 7:10)');
                y = euler(1, :)' / angle;
                from = 0;
            elseif step(1) == 4
                cfg.yaw_sp = frames.degToRad(step(2));
                cfg.position_sp = start;
                log = run_loop(cfg);
                euler = frames.quatToEuler(log.state(:, 7:10)');
                y = unwrap(euler(3, :)') / cfg.yaw_sp;
                from = 0;
            else
                target(step(1)) = target(step(1)) + step(2);
                from = 1;
                cfg.position_sp_times_s = [0 from];
                cfg.position_sp = [start target];
                log = run_loop(cfg);
                y = (log.state(:, step(1)) - start(step(1))) / step(2);
            end
            m = eval.stepMetrics(log.time_s, y, from);
            command = log.control;
        end
    end
end
