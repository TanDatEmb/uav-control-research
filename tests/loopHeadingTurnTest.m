classdef loopHeadingTurnTest < matlab.unittest.TestCase
    % Large heading changes in the closed loop (issue #360, tools/run_loop.m): in smoothed segments the setpoint stays within
    % the PX4 limits and no motor reaches a limit; a direct half turn saturates yaw and must not wind up the integral.

    properties (Constant)
        Turns = [2 3]   % segments of config/scenario/mission_turns.m
    end

    properties (TestParameter)
        gains = struct("px4", struct(), "draft", loopHeadingTurnTest.draft())
        direction = struct("right", 1, "left", -1)
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tools", "tests", "config", "config/vehicle", "config/alloc", "config/ctrl", "config/estimator", ...
                    "config/profiles", "config/env", "config/power", "config/scenario"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function smoothedTurnsKeepTheMotorsOffTheirLimits(testCase, gains)
            mission = mission_turns();
            [log, heading, rate] = loopHeadingTurnTest.fly(loopHeadingTurnTest.config(gains));
            loopHeadingTurnTest.verifySetpoint(testCase, mission, heading);
            result = loopHeadingTurnTest.measure(mission, log.time_s, log.state(:, 7:10), log.control, rate(:, 1:2));
            loopHeadingTurnTest.verifyTurns(testCase, result);
            testCase.verifyFalse(log.armed(end), "ends disarmed");
        end

        function directHalfTurnDoesNotWindUp(testCase, gains, direction)
            % 179.9 deg at once, from hover. While yaw is saturated in the direction of the turn the rate error still asks for
            % more, so without the anti-windup of PX4 the integral would grow at every one of these steps.
            start = [0; 0; -10; 0; 0; 0; 1; 0; 0; 0; 0; 0; 0];
            cfg = struct("duration_s", 6, "initial_state", start, "attitude_control", true, "position_control", true, ...
                "position_sp", start(1:3), "yaw_sp", direction * frames.degToRad(179.9), "gains", gains, ...
                "thrust_sp", [0; 0; -loopAttitudeStepTest.hoverThrust("x500_corrected")]);
            [~, ~, rate] = loopHeadingTurnTest.fly(cfg);
            integral = rate(:, 2);
            flag = rate(:, 3:4);   % positive, negative
            error = rate(:, 5);
            growth = [integral(1); diff(integral)];
            towards = flag(:, 1 + (direction < 0)) > 0;
            pushing = towards & direction * error > 0;
            testCase.log(1, sprintf("saturated for %.3f s, pushing further for %.3f s, largest integral %.4f", ...
                0.002 * nnz(towards), 0.002 * nnz(pushing), max(abs(integral))));
            testCase.assertGreaterThan(nnz(pushing), 50, "the step saturates yaw for more than 0.1 s");
            testCase.verifyLessThanOrEqual(max(growth(flag(:, 1) > 0)), 0, "positive saturation");
            if any(flag(:, 2) > 0)
                testCase.verifyGreaterThanOrEqual(min(growth(flag(:, 2) > 0)), 0, "negative saturation");
            end
            testCase.verifyEqual(growth(pushing), zeros(nnz(pushing), 1), "held");
            testCase.verifyGreaterThan(max(abs(growth)), 0, "the integral acts outside saturation");
        end
    end

    methods (Static)
        function g = draft()
            % Draft gain set of issue #361: calculated for a motor lag of 35 ms and no motor tilt, not a tuned result.
            g = struct("MC_ROLLRATE_P", 0.18, "MC_ROLLRATE_I", 0.3, "MC_ROLLRATE_D", 0.004, "MC_PITCHRATE_P", 0.18, ...
                "MC_PITCHRATE_I", 0.3, "MC_PITCHRATE_D", 0.004, "MC_ROLL_P", 6.5, "MC_PITCH_P", 6.5, "MC_YAWRATE_P", 0.6, ...
                "MC_YAWRATE_I", 0.2, "MC_YAW_TQ_CUTOFF", 6, "MPC_XY_VEL_P_ACC", 2.8, "MPC_XY_VEL_I_ACC", 0.8, ...
                "MPC_XY_VEL_D_ACC", 0.15, "MPC_Z_P", 1.4);
        end

        function cfg = config(gains)
            cfg = mission_config(mission_turns());
            cfg.gains = gains;
        end

        function result = measure(mission, t, q, control, integral)
            % One row per turn: overshoot, time until the heading stays within 2 deg, largest yaw integral and smallest distance
            % of a motor command to 0 or 1. q (n x 4) and control (n x 4) at the times t; integral: time and value.
            start = [mission.segments.start_s];
            yaw = [mission.segments.yaw_rad];
            angles = frames.quatToEuler(q');
            result = table();
            for i = loopHeadingTurnTest.Turns
                in = t >= start(i) - 1e-9 & t < start(i + 1) - 1e-9;
                step = yaw(i) - yaw(i - 1);
                psi = unwrap(angles(3, in)');
                begin = mod(psi(1) - yaw(i - 1) + pi, 2 * pi) - pi;
                left = abs(step) - sign(step) * (psi - psi(1) + begin);   % what is left of the turn, negative past the goal
                time = t(in) - start(i);
                outside = find(abs(left) > frames.degToRad(2), 1, "last");
                settled = Inf;
                if outside < numel(time), settled = time(outside + 1); end
                part = integral(:, 1) >= start(i) - 1e-9 & integral(:, 1) < start(i + 1) - 1e-9;
                motors = control(in, :);
                result = [result; table(frames.radToDeg(step), frames.radToDeg(max(0, -min(left))), settled, ...
                    max(abs(integral(part, 2))), min(min(motors, 1 - motors), [], "all"), ...
                    'VariableNames', ["turn_deg", "overshoot_deg", "within_2_deg_s", "yaw_integral", "motor_margin"])]; %#ok<AGROW>
            end
        end

        function verifyTurns(testCase, result)
            testCase.log(1, formattedDisplayText(result));
            testCase.verifyGreaterThan(result.motor_margin, 0, "a motor reaches a limit");
            testCase.verifyTrue(all(isfinite(result.within_2_deg_s)), "every turn arrives");
        end

        function verifySetpoint(testCase, mission, heading)
            % heading: time, yaw and yawspeed of the trajectory setpoint, one row per 20 ms. Slack as in ctrlGotoTest.
            p = px4_default_gains().px4_default_gains;
            rateMax = frames.degToRad(p.MPC_YAWRAUTO_MAX);
            start = [mission.segments.start_s];
            peak = frames.degToRad([42.4 60]);   % by hand: sqrt(angle * MPC_YAWRAUTO_ACC), at most MPC_YAWRAUTO_MAX
            for k = 1:2
                i = loopHeadingTurnTest.Turns(k);
                in = heading(:, 1) >= start(i) - 1e-9 & heading(:, 1) < start(i + 1) - 1e-9;
                speed = heading(in, 3);
                moved = mod(diff(heading(in, 2)) + pi, 2 * pi) - pi;
                testCase.verifyLessThanOrEqual(max(abs(speed)), rateMax * (1 + 1e-9), "heading rate");
                testCase.verifyLessThanOrEqual(max(abs(moved)) / 0.02, rateMax * (1 + 1e-9), "heading rate from the angle");
                testCase.verifyLessThanOrEqual(max(abs(diff([0; speed]))) / 0.02, ...
                    frames.degToRad(p.MPC_YAWRAUTO_ACC) * (1 + 1e-6), "heading acceleration");
                testCase.verifyGreaterThan(max(abs(speed)), 0.9 * peak(k), "the turn uses the limits");
                testCase.verifyEqual(sum(moved), mission.segments(i).yaw_rad - mission.segments(i - 1).yaw_rad, "AbsTol", 0.01, ...
                    "the whole turn, in the direction of the mission");
            end
        end

        function [log, heading, rate] = fly(cfg)
            % run_loop with two blocks that also keep what the log has not: heading (time, yaw, yawspeed of the setpoint, 50 Hz) and
            % rate (time, yaw integral after the step, positive and negative saturation, yaw rate error, 500 Hz).
            rows = models.firstFlightSchedule();
            for i = 1:numel(rows)
                rows(i).call = replace(rows(i).call, ["models.flightSequencerStep(", "models.rateControlStep("], ...
                    ["loopHeadingTurnTest.sequencer(", "loopHeadingTurnTest.rateControl("]);
            end
            loopHeadingTurnTest.keep("clear");
            log = run_loop(cfg, rows);
            [heading, rate] = loopHeadingTurnTest.keep("read");
            rate = [0.002 * (0:height(rate) - 1)', rate];
        end

        function varargout = sequencer(varargin)
            [varargout{1:7}] = models.flightSequencerStep(varargin{:});
            sp = varargout{1};
            loopHeadingTurnTest.keep("heading", [util.timeUsToS(sp.timestamp), sp.yaw, sp.yawspeed]);
        end

        function varargout = rateControl(varargin)
            [varargout{1:4}] = models.rateControlStep(varargin{:});
            [rates, target, positive, negative] = varargin{[1 2 6 7]};
            loopHeadingTurnTest.keep("rate", [varargout{4}.rate_int(3), positive(3), negative(3), target(3) - rates.xyz(3)]);
        end

        function [heading, rate] = keep(what, row)
            persistent h r
            switch what
                case "clear", h = {}; r = {};
                case "heading", h{end + 1, 1} = row;
                case "rate", r{end + 1, 1} = row;
            end
            if nargout > 0, heading = vertcat(h{:}); rate = vertcat(r{:}); end
        end
    end
end
