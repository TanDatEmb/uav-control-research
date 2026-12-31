classdef evalControlQualityTest < matlab.unittest.TestCase
    % eval.averageStepResponse on systems with a known step response, and eval.controlQuality on a made-up log (issue #370).

    properties (Constant)
        Dt = 0.01;   % s
        W = 2;       % rad/s, second order with damping 0.4: overshoot 25.4 %
        Z = 0.4;
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "src")));
        end
    end

    methods (Static)
        function y = known(t)
            % Unit step response of the second order system.
            w = evalControlQualityTest.W; z = evalControlQualityTest.Z; d = w * sqrt(1 - z ^ 2);
            y = (t >= 0) .* (1 - exp(-z * w * t) .* (cos(d * t) + z * w / d * sin(d * t)));
        end

        function [t, u, y, told] = flight(starts, levels, length_s)
            % Steps of the command and the exact response of the second order system.
            t = (0:evalControlQualityTest.Dt:length_s)'; u = zeros(size(t)); y = u; told = false(size(t)); before = 0;
            for i = 1:numel(starts)
                on = t >= starts(i) - 1e-9;
                u(on) = levels(i); told(find(on, 1)) = true;
                y(on) = y(on) + (levels(i) - before) * evalControlQualityTest.known(t(on) - starts(i)); before = levels(i);
            end
        end

        function [t, setpoint, speed, told] = windLoop(position, wind, limit)
            % Position P around a velocity P loop with a lag: the velocity setpoint is made from the measurement.
            dt = evalControlQualityTest.Dt; n = numel(position); t = (0:n - 1)' * dt;
            setpoint = zeros(n, 1); speed = setpoint; p = 0; v = 0; a = 0;
            for k = 1:n
                setpoint(k) = position(k) - p; speed(k) = v;
                a = a + dt / 0.1 * (min(max(4 * (setpoint(k) - v), -limit), limit) - a);
                v = v + dt * (a + wind(k)); p = p + dt * v;
            end
            told = [false; diff(position) ~= 0];
        end

        function log = madeUpLog()
            % Every topic follows its setpoint as the known system. Yaw goes from 170 to 190 deg, through the jump at 180.
            [t, u, y] = evalControlQualityTest.flight([15 30 45 60 75 90], [1 0 1 -1 0 1], 110);
            stamp = @(varargin) timetable(seconds(t), varargin{:});
            half = @(a) [cos(a / 2), zeros(numel(a), 2), sin(a / 2)];
            tenth = frames.degToRad(10); start = frames.degToRad(170);
            s.takeoff_status = stamp(uint8(5 * (t >= 2)), 'VariableNames', {'takeoff_state'});
            s.vehicle_angular_velocity = stamp(y * [0.1 0.2 0.3], 'VariableNames', {'xyz'});
            s.rates_sp = stamp(0.1 * u, 0.2 * u, 0.3 * u, 'VariableNames', {'roll', 'pitch', 'yaw'});
            s.vehicle_attitude = stamp(half(start + 2 * tenth * y), 'VariableNames', {'q'});
            s.vehicle_attitude_setpoint = stamp(half(start + 2 * tenth * u), 'VariableNames', {'q_d'});
            s.vehicle_local_position = stamp(5 + y, 0 * y, -3 + y, y, 0 * y, y, 'VariableNames', {'x', 'y', 'z', 'vx', 'vy', 'vz'});
            s.vel_sp = stamp(u * [1 0 1], 'VariableNames', {'Data'});
            none = nan(numel(t), 3);
            s.trajectory_setpoint = stamp([5 + u, 0 * u, -3 + u], none, none, start + 2 * tenth * u, nan(size(t)), ...
                'VariableNames', {'position', 'velocity', 'acceleration', 'yaw', 'yawspeed'});
            motor = 0.5 * ones(numel(t), 4); motor(t >= 100, 2) = 1;
            s.actuator_motors = stamp([motor, nan(numel(t), 8)], 'VariableNames', {'control'});
            s.torque_sp = stamp(repmat([0.1 0.2 0.3], numel(t), 1), 'VariableNames', {'Data'});
            s.torque_setpoint_achieved = stamp(t < 99, 'VariableNames', {'Data'});
            log = struct("signals", s);
        end
    end

    methods (Test)
        function everyLoopHasItsTraceAndTimeline(testCase)
            % The tracking page needs no step: every loop has the course of the flight, how far the setpoint moved and the errors (issue #397).
            report = eval.controlQuality(testCase.madeUpLog());
            testCase.assertNumElements(report.loops, 12);
            n = numel(report.timeline.time_s);
            testCase.verifyEqual(n, 1101, "AbsTol", 2, "110 s at 10 Hz");
            testCase.verifyEqual(report.timeline.time_s(2) - report.timeline.time_s(1), 0.1, "AbsTol", 1e-6);
            testCase.verifyTrue(all(report.timeline.at_limit(report.timeline.time_s >= 100.2)) && ~any(report.timeline.at_limit(report.timeline.time_s < 99.8)), "motor 2 at its limit from 100 s");
            testCase.verifyTrue(all(report.timeline.torque_missed(report.timeline.time_s >= 99.2 & report.timeline.flying)) && ~any(report.timeline.torque_missed(report.timeline.time_s < 98.8)));
            for loop = report.loops
                testCase.verifyEqual(numel(loop.trace.time_s), n);
                testCase.verifyEqual(loop.trace.error, loop.trace.estimate - loop.trace.setpoint, "the error is estimate minus setpoint");
            end
            north = report.loops(10);   % position north: 5 + u, u from -1 to 1
            testCase.verifyEqual(north.set_range, 2, "AbsTol", 1e-9, "the setpoint goes from -1 to 1 m of the mean");
            testCase.verifyGreaterThan(north.moving_pct, 10); testCase.verifyLessThan(north.moving_pct, 90);
            testCase.verifyGreaterThan(north.move_rms, 5 * north.hold_rms, "the error is made while the setpoint moves");
            east = report.loops(11);
            testCase.verifyEqual([east.moving_pct, east.set_range], [0 0]);
            testCase.verifyTrue(isnan(east.move_rms) && isnan(east.lag_s), "no motion, no figure");
        end

        function aShortMissOfTheTorqueStaysOnTheTimeline(testCase)
            log = testCase.madeUpLog(); s = log.signals; s.torque_setpoint_achieved.Data(5000:5001) = false;   % 20 ms at 50 s
            log.signals = s; report = eval.controlQuality(log); tl = report.timeline;
            at = find(tl.torque_missed & tl.time_s < 90);
            testCase.assertNotEmpty(at); testCase.verifyEqual(tl.time_s(at([1 end]))', [50 50], "AbsTol", 0.15, "one bin of 0.1 s, at the time it happened");
        end

        function aLogShorterThanItsLookBackGivesNoFigureAndNoError(testCase)
            log = testCase.madeUpLog(); names = string(fieldnames(log.signals))';
            for name = names, log.signals.(name) = log.signals.(name)(1:150, :); end   % 1.5 s, on the ground
            report = eval.controlQuality(log);
            testCase.verifyTrue(all(isnan([report.loops.error_rms])) && all(isnan([report.loops.moving_pct])) && all(isnan([report.loops.lag_s])));
        end

        function theDelayBehindTheSetpointIsFound(testCase)
            log = testCase.madeUpLog(); s = log.signals; wait = 30;   % 0.3 s at 100 Hz
            u = s.vel_sp.Data(:, 1); s.vehicle_local_position.vx = [zeros(wait, 1); u(1:end - wait)];
            log.signals = s; report = eval.controlQuality(log);
            testCase.verifyEqual(report.loops(7).lag_s, 0.3, "AbsTol", 0.011, "within one sample of 10 ms");
        end

        function fewStepsGiveTheKnownResponse(testCase)
            [t, u, y, told] = testCase.flight([15 30 45 60], [1 -1 0.5 0], 80);
            r = eval.averageStepResponse(t, u, y, true(size(t)), told, 8, 0.05);
            testCase.assertEqual([r.size, r.reason], ["all", ""]);
            truth = testCase.known(r.lag_s);
            testCase.verifyLessThan(max(abs(r.response - truth)), 0.05);
            testCase.verifyLessThan(max(r.spread), 0.05, "the parts of a linear flight agree");
            top = pi / (testCase.W * sqrt(1 - testCase.Z ^ 2));
            rise = fzero(@(x) testCase.known(x) - 0.9, [0 top]) - fzero(@(x) testCase.known(x) - 0.1, [0 top]);
            testCase.verifyEqual(r.rise_s, rise, "AbsTol", 0.05 * 8);
            testCase.verifyEqual(r.rise_s, rise, "RelTol", 0.1);
            testCase.verifyEqual(r.overshoot_pct, 100 * exp(-pi * testCase.Z / sqrt(1 - testCase.Z ^ 2)), "AbsTol", 3);
            testCase.verifyEqual(r.steady_error_pct, 0, "AbsTol", 1);
            late = r.lag_s(find(abs(truth - 1) > 0.02, 1, "last"));
            testCase.verifyEqual(r.settle_s, late, "AbsTol", 0.4, "into the 2 % band");
            testCase.verifyGreaterThan(size(r.single, 2), 10);
            testCase.verifyLessThan(max(abs(r.single - truth), [], "all"), 0.1, "every single response is the known one");
            testCase.verifyTrue(r.overshoot_range_pct(1) <= r.overshoot_pct + 1 && r.overshoot_range_pct(2) >= r.overshoot_pct - 1);
        end

        function oneStepHasNoSpread(testCase)
            [t, u, y, told] = testCase.flight(12, 1, 24);
            r = eval.averageStepResponse(t, u, y, true(size(t)), told, 8, 0.05);
            testCase.assertEqual([r.reason, string(r.blocks)], ["", "1"]);
            testCase.verifyLessThan(max(abs(r.response - testCase.known(r.lag_s))), 0.05);
            testCase.verifyTrue(all(isnan(r.spread)));
            truth = testCase.known(r.lag_s);
            testCase.verifyEqual(r.overshoot_pct, 100 * (max(truth) - 1), "AbsTol", 3);
            testCase.verifyEqual(r.settle_s, r.lag_s(find(abs(truth - 1) > 0.02, 1, "last")), "AbsTol", 0.4);
        end

        function noiseStaysInsideTheBand(testCase)
            levels = repmat([1 -0.6 0.4 -1 0.7 0], 1, 6);
            [t, u, y, told] = testCase.flight(10:6:190, levels(1:31), 200);
            noise = 0.2 * randn(RandStream("mt19937ar", Seed = 1), size(t));
            r = eval.averageStepResponse(t, u, y + noise, true(size(t)), told, 8, 0.05);
            testCase.assertEqual(r.reason, "");
            wrong = abs(r.response - testCase.known(r.lag_s));
            testCase.verifyLessThan(max(wrong), 0.08);
            testCase.verifyGreaterThan(max(r.spread), 0.005, "noise is in the band");
            testCase.verifyGreaterThan(mean(wrong <= r.spread), 0.9);
            testCase.verifyEqual(r.settle_s, NaN, "2 % cannot be judged in this noise");
        end

        function aLoopThatMissesItsCommandShowsIt(testCase)
            [t, u, y, told] = testCase.flight([15 30 45 60], [1 -1 1 0], 80);
            r = eval.averageStepResponse(t, u, 0.7 * y, true(size(t)), told, 8, 0.05);
            whole = eval.averageStepResponse(t, u, y, true(size(t)), told, 8, 0.05);
            testCase.verifyEqual(r.steady_error_pct, 30, "AbsTol", 1);
            testCase.verifyEqual([r.rise_s, r.settle_s, r.overshoot_pct], [whole.rise_s, whole.settle_s, whole.overshoot_pct], "AbsTol", 1e-6, ...
                "the other figures are about the final value");
        end

        function aSetpointMadeByWindGivesNoCurve(testCase)
            % Without a command the velocity setpoint only answers the wind. The fit alone would accept the wrong curve.
            n = 9001; stream = RandStream("mt19937ar", Seed = 3);
            wind = filter(1, [1, -0.995], randn(stream, n, 1)); wind = 0.3 * wind / std(wind);
            [t, setpoint, speed, told] = testCase.windLoop(zeros(n, 1), wind, Inf);
            r = eval.averageStepResponse(t, setpoint, speed, true(n, 1), told, 5, 0.01);
            testCase.verifyEqual(r.reason, "no command on this axis");
            told(1500:1500:9000) = true;   % the mission commands another axis only
            r = eval.averageStepResponse(t, setpoint, speed, true(n, 1), told, 5, 0.01);
            testCase.verifyTrue(all([r.reason] ~= ""));
            testCase.verifyTrue(all(isnan(vertcat(r.response))) && all(isnan([r.rise_s, r.overshoot_pct])));
        end

        function oneNoisyManoeuvreGivesNoCurve(testCase)
            % Nothing in the flight can check it, so it must explain nearly everything (slow noise looks like a response, no fit can tell).
            [t, u, y, told] = testCase.flight(12, 1, 24);
            noise = 0.25 * randn(RandStream("mt19937ar", Seed = 5), size(t));
            r = eval.averageStepResponse(t, u, y + noise, true(size(t)), told, 8, 0.05);
            testCase.verifyEqual(r.reason, "command does not explain the motion");
        end

        function aSlowCommandDoesNotShowTheResponse(testCase)
            t = (0:0.01:120)'; u = sin(2 * pi * t / 40);
            r = eval.averageStepResponse(t, u, sin(2 * pi * (t - 0.5) / 40), true(size(t)), true(size(t)), 8, 0.05);
            testCase.verifyEqual(r.reason, "command does not show the whole response", "only the slow part of the loop was moved");
        end

        function windOnAnAxisWithoutACommandGivesNoCurve(testCase)
            % The mission moves the other axes every few seconds; the setpoint east answers only the wind.
            log = testCase.madeUpLog(); s = log.signals; n = height(s.vel_sp); stream = RandStream("mt19937ar", Seed = 3);
            wind = filter(1, [1, -0.995], randn(stream, n, 1)); wind = 0.3 * wind / std(wind);
            [~, setpoint, speed] = testCase.windLoop(zeros(n, 1), wind, Inf);
            s.vel_sp.Data(:, 2) = setpoint; s.vehicle_local_position.vy = speed;
            s.trajectory_setpoint.position(:, 1) = 5 + floor((0:n - 1)' / 300) / 100;
            log.signals = s; report = eval.controlQuality(log);
            testCase.verifyEqual(report.loops(8).step.reason, "no command on this axis");
        end

        function hiddenStartsOfTheStepsGiveNoCurve(testCase)
            [t, u, y, told] = testCase.flight([15 40 65 90], [1 -1 1 0], 115);
            usable = true(size(t));
            for start = [15 40 65 90], usable(t >= start - 0.1 & t < start + 2) = false; end
            r = eval.averageStepResponse(t, u, y, usable, told, 8, 0.05);
            testCase.verifyTrue(all([r.reason] ~= ""), "nothing of the first 2 s was seen");
        end

        function limitsSeparateSmallAndLargeCommands(testCase)
            position = zeros(14001, 1); starts = 1500:1500:12000; levels = [0.5 0 -0.5 0 8 0 -8 0];
            for i = 1:8, position(starts(i):end) = levels(i); end
            [t, setpoint, speed, told] = testCase.windLoop(position, zeros(size(position)), 3);
            r = eval.averageStepResponse(t, setpoint, speed, true(size(t)), told, 5, 0.01);
            testCase.assertEqual([r.size], ["small", "large"]);
            testCase.assertEqual(r(1).reason, "");
            % the linear loop alone: v' = a, a' = (4 (1 - v) - a) / 0.1
            linear = zeros(numel(r(1).lag_s), 1); lagged = (0:0.001:5)'; v = 0; a = 0; path = zeros(size(lagged));
            for k = 1:numel(lagged), path(k) = v; a = a + 0.01 * (4 * (1 - v) - a); v = v + 0.001 * a; end
            linear(:) = interp1(lagged, path, r(1).lag_s, "linear", "extrap");
            testCase.verifyLessThan(max(abs(r(1).response - linear)), 0.05);
            testCase.assertEqual(r(2).reason, "");
            testCase.verifyTrue(max(abs(r(2).response - linear)) > 0.1, "a limited step is another response");
        end

        function theOuterLoopMayMoveTheSetpointForSeconds(testCase)
            % The velocity setpoint decays for seconds after a position step: that is the answer to a command, not to wind.
            position = zeros(9001, 1);
            for i = 1:5, position(1500 * i:end) = mod(i, 2); end
            [t, setpoint, speed, told] = testCase.windLoop(position, zeros(size(position)), Inf);
            r = eval.averageStepResponse(t, setpoint, speed, true(size(t)), told, 1, 0.01);
            testCase.assertEqual([r.size, r.reason], ["all", ""], "the slow ends of the decay are not small commands");
            fine = (0:0.001:1)'; v = 0; a = 0; path = zeros(size(fine));
            for k = 1:numel(fine), path(k) = v; a = a + 0.01 * (4 * (1 - v) - a); v = v + 0.001 * a; end
            testCase.verifyLessThan(max(abs(r.response - interp1(fine, path, r.lag_s, "linear", "extrap"))), 0.05);
        end

        function smallCommandsAreNotShown(testCase)
            [t, u, y, told] = testCase.flight([15 30 45], [1 -1 0], 60);
            r = eval.averageStepResponse(t, 1e-3 * u, 1e-3 * y, true(size(t)), told, 8, 0.05);
            testCase.verifyEqual(r.reason, "command too small");
            r = eval.averageStepResponse(t(1:900), u(1:900), y(1:900), true(900, 1), told(1:900), 8, 0.05);
            testCase.verifyEqual(r.reason, "flight too short");
        end

        function wrongInputs(testCase)
            t = (0:0.01:20)'; on = true(size(t));
            f = @(varargin) @() eval.averageStepResponse(varargin{:});
            testCase.verifyError(f(t', t, t, on, on, 1, 1), "eval:input");
            testCase.verifyError(f([t(1:end - 1); 30], t, t, on, on, 1, 1), "eval:input");
            testCase.verifyError(f(t, nan(size(t)), t, on, on, 1, 1), "eval:input");
            testCase.verifyError(f(t, t, t, double(on), on, 1, 1), "eval:input");
            testCase.verifyError(f(t, t, t, on, on, 0, 1), "eval:input");
            testCase.verifyError(@() eval.controlQuality(struct("signals", struct())), "eval:input");
        end

        function theReportOfAMadeUpLog(testCase)
            report = eval.controlQuality(testCase.madeUpLog());
            loops = report.loops;
            withTruth = testCase.madeUpLog(); withTruth.signals.vehicle_local_position_groundtruth = withTruth.signals.vel_sp;
            testCase.verifyTrue(isequaln(eval.controlQuality(withTruth), report), "a truth topic changes nothing");
            testCase.assertNumElements(loops, 12);
            testCase.verifyEqual([loops(1:3:12).kind], ["rate", "attitude", "velocity", "position"]);
            for k = [6 7 10 12]   % yaw through 180 deg, velocity north, position north and down
                testCase.assertEqual(loops(k).step(1).reason, "", loops(k).kind + " " + loops(k).axis);
                testCase.verifyLessThan(max(abs(loops(k).step(1).response - testCase.known(loops(k).step(1).lag_s))), 0.06);
            end
            testCase.verifyNotEqual(loops(4).step.reason, "", "roll has no command");
            testCase.verifyNotEqual(loops(8).step.reason, "", "nor has the velocity east");
            [t, u, y] = testCase.flight([15 30 45 60 75 90], [1 0 1 -1 0 1], 110);
            error_ = y(t >= 2) - u(t >= 2);
            testCase.verifyEqual(loops(10).error_rms, rms(error_), "RelTol", 1e-3);
            testCase.verifyEqual(loops(10).error_mean, mean(error_), "RelTol", 1e-3);
            testCase.verifyEqual(loops(6).error_max, 20 * max(abs(error_)), "RelTol", 1e-3, "degrees");
            testCase.verifyEqual(loops(1).error_rms, frames.radToDeg(0.1 * rms(error_)), "RelTol", 1e-3);
            testCase.verifyEqual(report.flight_s, 108, "AbsTol", 0.02);
            testCase.verifyEqual(report.saturated_pct, 100 * 10 / 108, "AbsTol", 0.05);
            testCase.verifyEqual(report.torque_missed_pct, 100 * 11 / 108, "AbsTol", 0.05);
            testCase.verifyEqual(report.motor_movement, 0.5 / 4 / 108, "RelTol", 1e-3, "one of four motors moved once by 0.5");
            testCase.verifyEqual(report.torque_rms, [0.1 0.2 0.3], "AbsTol", 1e-12);
        end

        function aHalfTurnTakesTheWayOfTheVehicle(testCase)
            % The setpoint jumps by 180 deg; alone it could be unwrapped the other way than the vehicle turns.
            log = testCase.madeUpLog(); s = log.signals; [~, u, y] = testCase.flight([15 40 65 90], [1 0 1 0], 110);
            half = @(a) [cosd(a / 2), zeros(numel(a), 2), sind(a / 2)];
            s.vehicle_attitude.q = half(179.9 * y); s.vehicle_attitude_setpoint.q_d = half(-180.1 * (u > 0));
            s.trajectory_setpoint.yaw = u; log.signals = s;
            report = eval.controlQuality(log); r = report.loops(6);
            testCase.assertEqual(r.step(1).reason, "");
            testCase.verifyLessThan(max(abs(r.step(1).response - testCase.known(r.step(1).lag_s))), 0.06);
        end

        function anAttitudeSegmentLeavesOutTheOuterLoops(testCase)
            log = testCase.madeUpLog();
            target = log.signals.trajectory_setpoint; off = seconds(target.Time) >= 15;
            target.position(off, :) = NaN; target.yaw(off) = NaN;
            log.signals.trajectory_setpoint = target;
            report = eval.controlQuality(log);
            testCase.verifyEqual(report.loops(6).step(1).reason, "", "the attitude setpoint is the command now");
            testCase.verifyNotEqual(report.loops(7).step(1).reason, "", "the velocity setpoint is not used");
            testCase.verifyEqual(report.loops(7).error_rms, 0, "AbsTol", 1e-9, "only the hold before the segment counts");
        end
    end
end
