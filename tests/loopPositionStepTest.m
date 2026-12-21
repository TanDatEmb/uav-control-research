classdef loopPositionStepTest < matlab.unittest.TestCase
    % Closed position loop (issue #54, tools/run_loop.m with position_control on): position steps at 1 s from a hover in the
    % air on the x500_corrected profile. Prediction with PX4 defaults (simple model): X rise 1.15 s, overshoot 17 %, settle
    % 6.2 s; Z rise 1.55 s, overshoot 0 %, settle 4.7 s. Gates: XY settle <= 9 s and overshoot <= 20 %; Z settle <= 5.2 s and
    % overshoot <= 5 %. Metric definitions as in loopAttitudeStepTest (issue #57): rise 10-90 %, overshoot = peak over final,
    % settle = last time outside the 2 % band, final = mean of the last 2 s.

    properties (Constant)
        StepTime = 1;      % s
        Duration = 16;     % s
        Height = 10;       % m above home at the start
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tools", "config/vehicle", "config/alloc", "config/ctrl", "config/estimator", "config/profiles", "config/env", "config/power"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function xStepOfOneMetre(testCase)
            loopPositionStepTest.checkStep(testCase, 1, 1, 20, 9);
        end

        function xStepOfTwoMetres(testCase)
            loopPositionStepTest.checkStep(testCase, 1, 2, 20, 9);
        end

        function zStepOfHalfAMetreUp(testCase)
            loopPositionStepTest.checkStep(testCase, 3, -0.5, 5, 5.2);
        end

        function positionControlNeedsAttitudeControl(testCase)
            cfg = loopPositionStepTest.config(1, 1);
            cfg.attitude_control = false;
            testCase.verifyError(@() run_loop(cfg), "loop:config");
            cfg = loopPositionStepTest.config(1, 1);
            cfg.position_sp = [0; 0; -10];
            testCase.verifyError(@() run_loop(cfg), "loop:config", "one column per time");
        end
    end

    methods (Static, Access = private)
        function cfg = config(axis, step)
            start = [0; 0; -loopPositionStepTest.Height];
            target = start;
            target(axis) = target(axis) + step;
            hover = x500_corrected().x500_corrected.MPC_THR_HOVER;
            cfg = struct("duration_s", loopPositionStepTest.Duration, "profile", "x500_corrected", ...
                "initial_state", [start; 0; 0; 0; 1; 0; 0; 0; 0; 0; 0], "thrust_sp", [0; 0; -hover], ...
                "attitude_control", true, "position_control", true, ...
                "position_sp_times_s", [0 loopPositionStepTest.StepTime], "position_sp", [start target], "yaw_sp", 0);
        end

        function checkStep(testCase, axis, step, overshootGate, settleGate)
            log = run_loop(loopPositionStepTest.config(axis, step));
            start = [0 0 -loopPositionStepTest.Height];
            % response in the direction of the step, as a distance from the start
            y = (log.state(:, axis) - start(axis)) * sign(step);
            m = loopPositionStepTest.metrics(log.time_s, y, loopPositionStepTest.StepTime);
            testCase.log(1, sprintf("axis %d step %g: rise %.3f s, overshoot %.2f %%, settle %.3f s, final %.4f m", ...
                axis, step, m.rise_s, m.overshoot_pct, m.settle_s, m.final));
            testCase.verifyEqual(m.final, abs(step), "RelTol", 0.02, "reaches the setpoint");
            testCase.verifyLessThanOrEqual(m.overshoot_pct, overshootGate, "overshoot");
            testCase.verifyLessThanOrEqual(m.settle_s, settleGate, "settle (last time outside 2 %)");
            testCase.verifyLessThan(max(abs(log.vel_sp(log.time_s < loopPositionStepTest.StepTime, axis))), 0.2, "quiet before the step");
            testCase.verifyGreaterThan(max(abs(log.vel_sp(:, axis))), 0.3, "the position loop commands the step");
            testCase.verifyEqual(log.thrust_sp(1, :), [0 0 -x500_corrected().x500_corrected.MPC_THR_HOVER], "AbsTol", 0.02);
        end

        function m = metrics(t, y, t0)
            i0 = find(t >= t0, 1);
            y = y(i0:end); tt = t(i0:end) - t0;
            final = mean(y(tt >= tt(end) - 2));
            tLo = tt(find(y >= 0.1 * final, 1)); tHi = tt(find(y >= 0.9 * final, 1));
            m.rise_s = tHi - tLo;
            m.overshoot_pct = max(0, (max(y) - final) / final * 100);
            outside = abs(y - final) > 0.02 * abs(final);
            if any(outside)
                m.settle_s = tt(min(find(outside, 1, "last") + 1, numel(tt)));
            else
                m.settle_s = 0;
            end
            m.final = final;
        end
    end
end
