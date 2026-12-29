classdef loopHeadingTurnTest < matlab.unittest.TestCase
    % Large heading changes in the closed loop (issue #360, tools/run_loop.m): in smoothed segments the setpoint stays within
    % the PX4 limits and no motor reaches a limit; a direct half turn saturates yaw and must not wind up the integral.

    properties (Constant)
        Turns = [2 3]   % segments of config/scenario/mission_turns.m
    end

    properties (TestParameter)
        gains = struct("px4", struct(), "draft", loopHeadingTurnTest.draft())
        direction = struct("right", 1, "left", -1)
        motor = struct("standard", "motor_params", "lag35ms", "motor_params_lag_35ms")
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
            % At a motor lag of 35 ms; modelHeadingTurnTest flies the standard motors too.
            mission = mission_turns();
            [log, heading, rate] = loopHeadingTurnTest.fly(loopHeadingTurnTest.config(gains, "motor_params_lag_35ms"));
            loopHeadingTurnTest.verifySetpoint(testCase, mission, heading);
            result = loopHeadingTurnTest.measure(mission, log.time_s, log.state(:, 7:10), log.control, rate.time_s, rate.integral);
            loopHeadingTurnTest.verifyTurns(testCase, mission, result, log.time_s, log.torque_setpoint_achieved);
            testCase.verifyFalse(log.armed(end), "ends disarmed");
        end

        function directHalfTurnDoesNotWindUp(testCase, gains, direction, motor)
            % 179.9 deg at once, from hover. While yaw is saturated in the direction of the turn the rate error still asks for
            % more, so without the anti-windup of PX4 the integral would grow at every one of these steps.
            start = [0; 0; -10; 0; 0; 0; 1; 0; 0; 0; 0; 0; 0];
            cfg = struct("duration_s", 6, "initial_state", start, "attitude_control", true, "position_control", true, ...
                "position_sp", start(1:3), "yaw_sp", direction * frames.degToRad(179.9), "gains", gains, "motor_params", motor, ...
                "thrust_sp", [0; 0; -loopAttitudeStepTest.hoverThrust("x500_corrected")]);
            [~, ~, rate] = loopHeadingTurnTest.fly(cfg);
            growth = diff([0; rate.integral]);
            towards = rate.positive;
            if direction < 0, towards = rate.negative; end
            pushing = towards & direction * rate.error > 0;
            testCase.log(1, sprintf("saturated for %.3f s, pushing further for %.3f s, largest integral %.4f", ...
                0.002 * nnz(towards), 0.002 * nnz(pushing), max(abs(rate.integral))));
            testCase.assertGreaterThan(nnz(pushing), 50, "the step saturates yaw for more than 0.1 s");
            testCase.verifyEqual(growth(pushing), zeros(nnz(pushing), 1), "held");
            testCase.verifyTrue(all(growth(rate.positive) <= 0), "positive saturation");
            testCase.verifyTrue(all(growth(rate.negative) >= 0), "negative saturation");
            % Nothing but the saturation holds it: not the ground, the limit of the integral or the factor that is 0 from 400 deg/s on.
            limit = px4_default_gains().px4_default_gains.MC_YR_INT_LIM;
            testCase.verifyTrue(all(rate.active(pushing)), "armed and not landed");
            testCase.verifyLessThan(max(abs(rate.integral(pushing))), limit);
            testCase.verifyLessThan(max(abs(rate.error(pushing))), frames.degToRad(400));
            after = find(towards, 1, "last") + 1;
            testCase.verifyGreaterThan(max(abs(growth(after:end))), 0, "it acts again after the saturation");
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

        function cfg = config(gains, motor)
            cfg = mission_config(mission_turns());
            cfg.gains = gains;
            cfg.motor_params = motor;   % file of config/vehicle
        end

        function result = measure(mission, t, q, control, t_integral, integral)
            % One row per turn: overshoot, time until the heading stays within 2 deg, largest yaw integral and smallest distance
            % of a motor command to 0 or 1. q (n x 4) and control (n x 4) at the times t, integral at the times t_integral.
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
                if isempty(outside)
                    settled = 0;
                elseif outside < numel(time)
                    settled = time(outside + 1);
                end
                part = t_integral >= start(i) - 1e-9 & t_integral < start(i + 1) - 1e-9;
                motors = control(in, :);
                result = [result; table(frames.radToDeg(step), frames.radToDeg(max(0, -min(left))), settled, ...
                    max(abs(integral(part))), min(min(motors, 1 - motors), [], "all"), ...
                    'VariableNames', ["turn_deg", "overshoot_deg", "within_2_deg_s", "yaw_integral", "motor_margin"])]; %#ok<AGROW>
            end
        end

        function verifyTurns(testCase, mission, result, t, achieved)
            % achieved: torque_setpoint_achieved of the allocator at the times t.
            testCase.log(1, formattedDisplayText(result));
            start = [mission.segments.start_s];
            turns = loopHeadingTurnTest.Turns;
            testCase.verifyGreaterThan(result.motor_margin, 0, "a motor reaches a limit");
            testCase.verifyTrue(all(achieved(t >= start(turns(1)) - 1e-9 & t < start(turns(end) + 1) - 1e-9)), "the allocator gives every torque");
            testCase.verifyLessThan(result.within_2_deg_s, diff(start(turns(1):turns(end) + 1))' - 1, "every turn arrives and stays 1 s");
        end

        function verifySetpoint(testCase, mission, heading)
            % heading: time, yaw and yawspeed of the trajectory setpoint, one row per 20 ms. Slack as in ctrlGotoTest.
            p = px4_default_gains().px4_default_gains;   % the flights change neither of the two limits
            rateMax = frames.degToRad(p.MPC_YAWRAUTO_MAX);
            accMax = frames.degToRad(p.MPC_YAWRAUTO_ACC);
            start = [mission.segments.start_s];
            testCase.assertEqual(diff(heading(:, 1)), repmat(0.02, height(heading) - 1, 1), "AbsTol", 1e-9, "50 Hz");
            for i = loopHeadingTurnTest.Turns
                turn = mission.segments(i).yaw_rad - mission.segments(i - 1).yaw_rad;
                in = find(heading(:, 1) >= start(i) - 1e-9 & heading(:, 1) < start(i + 1) - 1e-9);
                speed = heading(in, 3);
                moved = mod(diff(heading([in(1) - 1; in], 2)) + pi, 2 * pi) - pi;   % from the last tick before the segment
                testCase.assertTrue(all(isfinite([speed; moved])), "a heading and a rate at every tick");
                testCase.verifyLessThanOrEqual(max(abs(speed)), rateMax * (1 + 1e-9), "heading rate");
                testCase.verifyLessThanOrEqual(max(abs(moved)) / 0.02, rateMax * (1 + 1e-9), "heading rate from the angle");
                testCase.verifyLessThanOrEqual(max(abs(diff([0; speed]))) / 0.02, accMax * (1 + 1e-6), "heading acceleration");
                testCase.verifyGreaterThan(max(abs(speed)), 0.9 * min(rateMax, sqrt(abs(turn) * accMax)), "the turn uses the limits");
                testCase.verifyEqual(sum(moved), turn, "AbsTol", 0.01, "the whole turn, in the direction of the mission");
            end
        end

        function [log, heading, rate] = fly(cfg)
            % run_loop with two blocks that also keep what the log has not: heading (time, yaw, yawspeed of the setpoint, 50 Hz) and
            % rate (table, 500 Hz: yaw integral after the step, yaw saturation, yaw rate error, active = armed and not landed).
            rows = models.firstFlightSchedule();
            for i = 1:numel(rows)
                rows(i).call = replace(rows(i).call, ["models.flightSequencerStep(", "models.rateControlStep("], ...
                    ["loopHeadingTurnTest.sequencer(", "loopHeadingTurnTest.rateControl("]);
            end
            loopHeadingTurnTest.keep("clear");
            log = run_loop(cfg, rows);
            [heading, rate] = loopHeadingTurnTest.keep("read");
            rate = table(rate(:, 1), rate(:, 2), rate(:, 3) > 0, rate(:, 4) > 0, rate(:, 5), rate(:, 6) > 0, ...
                'VariableNames', ["time_s", "integral", "positive", "negative", "error", "active"]);
        end

        function varargout = sequencer(varargin)
            [varargout{1:7}] = models.flightSequencerStep(varargin{:});
            sp = varargout{1};
            loopHeadingTurnTest.keep("heading", [util.timeUsToS(sp.timestamp), sp.yaw, sp.yawspeed]);
        end

        function varargout = rateControl(varargin)
            [varargout{1:4}] = models.rateControlStep(varargin{:});
            [rates, target, armed, positive, negative] = varargin{[1 2 4 6 7]};
            loopHeadingTurnTest.keep("rate", [util.timeUsToS(rates.timestamp), varargout{4}.rate_int(3), positive(3), negative(3), ...
                target(3) - rates.xyz(3), armed && ~varargout{3}]);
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
