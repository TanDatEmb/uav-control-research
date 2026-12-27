classdef ctrlHoverThrustTest < matlab.unittest.TestCase
    % Hover thrust estimator (issue #58): ctrl.hoverThrustEstimator and its Init against PX4 v1.18.0 mc_hover_thrust_estimator.
    % Unless stated: MPC_THR_HOVER 0.6 (limits 0.4 to 0.8), start in flight at z = -10, armed, level
    % attitude, tick k at k 20000 us, thrust setpoint and attitude 2 ms old. True hover thrust h: az = -g (T / h - 1).

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tests", "config/ctrl", "config/profiles", "icd"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function filterMatchesThePx4Class(testCase)
            % px4_hover_thrust_ekf.csv: inputs and outputs of the unmodified ZeroOrderHoverThrustEkf (v1.18.0, 935addf1),
            % compiled with g++ and driven as MulticopterHoverThrustEstimator::Run does, dt 0.02 s. True hover thrust 0.78, 0.42
            % from tick 201 and 1.0 (above the limit) from 501 (rejected, then recovery, once per sign), 0.5 at rising speed from 801, 0.3 (below the
            % limit) from 951.
            % PX4 computes in single precision, so the difference is its rounding: 1e-4 of the range of each output.
            root = fileparts(mfilename("fullpath"));
            v = readtable(fullfile(root, "fixtures", "px4_hover_thrust_ekf.csv"));
            [s, p, q] = ctrlHoverThrustTest.start();
            names = ["hover_thrust", "hover_thrust_var", "accel_innov", "accel_innov_var", "accel_innov_test_ratio", "accel_noise_var"];
            got = zeros(height(v), numel(names));
            for k = 1:height(v)
                in = ctrlHoverThrustTest.inputs(k);
                in.lpos.az = -v.accel_up(k);
                in.lpos.vx = 0.6 * v.speed_xy(k);
                in.lpos.vy = -0.8 * v.speed_xy(k);
                in.lpos.vz = v.speed_down(k);
                in.thrust.xyz = [0; 0; -v.thrust_up(k)];
                [out, s] = ctrlHoverThrustTest.step(in, s, p, q);
                got(k, :) = arrayfun(@(n) out.(n), names);
            end
            rejected = v.accel_innov(v.accel_innov_test_ratio >= 1);
            testCase.verifyGreaterThan([nnz(rejected > 0), nnz(rejected < 0)], [20 20], "with both signs");
            testCase.verifyGreaterThan(nnz(v.hover_thrust < 0.40001), 20, "the vectors reach the lower limit");
            testCase.verifyGreaterThan(nnz(v.speed_xy > 10), 20, "the vectors contain high speed");
            for i = 1:numel(names)
                want = v.(names(i));
                testCase.verifyEqual(got(:, i), want, "AbsTol", 1e-4 * (max(want) - min(want)), names(i));
            end
        end

        function firstFusionByHand(testCase)
            % T = h = 0.6, a = 1: P = 0.01 + 0.0036^2 0.02^2, H = -g / 0.6, S = H^2 P + 5, innovation 1.
            [s, p, q] = ctrlHoverThrustTest.start();
            in = ctrlHoverThrustTest.inputs(1);
            in.lpos.az = -1;
            out = ctrlHoverThrustTest.step(in, s, p, q);
            P = 0.01 + 0.0036^2 * 0.02^2;
            H = -9.80665 / 0.6;
            S = H^2 * P + 5;
            testCase.verifyEqual(out.accel_innov, 1, "AbsTol", 1e-12);
            testCase.verifyEqual(out.accel_innov_var, S, "AbsTol", 1e-12);
            testCase.verifyEqual(out.accel_innov_test_ratio, 1 / (9 * S), "AbsTol", 1e-12);
            testCase.verifyEqual(out.hover_thrust, 0.6 + P * H / S, "AbsTol", 1e-12, "more acceleration than expected: less hover thrust");
            testCase.verifyEqual(out.hover_thrust_var, P * 5 / S, "AbsTol", 1e-12);
        end

        function hoverReachesTheTrueValueWithinFiveSeconds(testCase)
            p = struct("MPC_THR_HOVER", 0.6);
            [s, p, q] = ctrlHoverThrustTest.start(p);
            for k = 1:250
                [out, s] = ctrlHoverThrustTest.step(ctrlHoverThrustTest.inputs(k, 0.5963, 0.5963), s, p, q);
            end
            testCase.verifyEqual(out.hover_thrust, 0.5963, "AbsTol", 1e-4);
            testCase.verifyTrue(out.valid);
        end

        function allocatedThrustAndAttitudeAreUsed(testCase)
            % 60 deg of roll halves the vertical part; the thrust that could not be allocated does not count.
            [s, p, q] = ctrlHoverThrustTest.start();
            in = ctrlHoverThrustTest.inputs(1);
            in.lpos.az = 0;
            in.att.q = [cosd(30); sind(30); 0; 0];
            in.thrust.xyz = [0; 0; -1];
            in.unallocated = [0; 0; -0.2];
            out = ctrlHoverThrustTest.step(in, s, p, q);
            testCase.verifyEqual(out.accel_innov, 9.80665 * (1 - 0.4 / 0.6), "AbsTol", 1e-12);
            % 30 deg of pitch up turns body x upward: down = -sin(30) x + cos(30) z.
            in.att.q = [cosd(15); 0; sind(15); 0];
            in.thrust.xyz = [0.1; 0; -0.5];
            in.unallocated = zeros(3, 1);
            out = ctrlHoverThrustTest.step(in, s, p, q);
            testCase.verifyEqual(out.accel_innov, 9.80665 * (1 - (0.05 + 0.5 * cosd(30)) / 0.6), "AbsTol", 1e-12);
        end

        function speedLowersTheWeight(testCase)
            % Scale max(1, |v_xy| - 10 + 1, |v_z| - 2 + 1) on the standard deviation: R = 5 scale^2.
            cases = [9.9 0 0 1; 12 0 0 3; 0 -12 0 3; 0 0 4 3; 0 0 -4 3; 12 0 6 5; 0 0 1.9 1];
            for i = 1:size(cases, 1)
                [s, p, q] = ctrlHoverThrustTest.start();
                in = ctrlHoverThrustTest.inputs(1);
                in.lpos.vx = cases(i, 1);
                in.lpos.vy = cases(i, 2);
                in.lpos.vz = cases(i, 3);
                out = ctrlHoverThrustTest.step(in, s, p, q);
                noise = out.accel_innov_var - (9.80665 / 0.6)^2 * (0.01 + 0.0036^2 * 0.02^2);
                testCase.verifyEqual(noise, 5 * cases(i, 4)^2, "AbsTol", 1e-10, "case " + i);
            end
        end

        function validAfterTwoSecondsOfSmallVariance(testCase)
            [s, p, q] = ctrlHoverThrustTest.start();
            valid = false(1, 300);
            small = false(1, 300);
            for k = 1:300
                [out, s] = ctrlHoverThrustTest.step(ctrlHoverThrustTest.inputs(k), s, p, q);
                valid(k) = out.valid;
                small(k) = out.hover_thrust_var < 0.001;
            end
            testCase.verifyGreaterThan(find(small, 1), 1, "the variance starts above the limit");
            testCase.verifyEqual(find(valid, 1), find(small, 1) + 100);
            testCase.verifyTrue(all(valid(find(valid, 1):end)));
        end

        function aBadInnovationOnlyDelaysTheFirstValid(testCase)
            % Before valid, a test ratio of 1 or more restarts the 2 s. After it, only the variance counts.
            [s, p, q] = ctrlHoverThrustTest.start();
            for k = 1:60
                [~, s] = ctrlHoverThrustTest.step(ctrlHoverThrustTest.inputs(k), s, p, q);
            end
            jump = ctrlHoverThrustTest.inputs(61);
            jump.lpos.az = -30;
            [out, s] = ctrlHoverThrustTest.step(jump, s, p, q);
            testCase.verifyGreaterThan(out.accel_innov_test_ratio, 1);
            first = NaN;
            for k = 62:200
                [out, s] = ctrlHoverThrustTest.step(ctrlHoverThrustTest.inputs(k), s, p, q);
                if out.valid && isnan(first)
                    first = k;
                end
            end
            testCase.verifyEqual(first, 162);
            jump = ctrlHoverThrustTest.inputs(201);
            jump.lpos.az = -30;
            out = ctrlHoverThrustTest.step(jump, s, p, q);
            testCase.verifyGreaterThan(out.accel_innov_test_ratio, 1);
            testCase.verifyTrue(out.valid);
        end

        function leavingTheConditionsSendsOneInvalidMessage(testCase)
            [ready, p, q] = ctrlHoverThrustTest.converged();
            for reason = ["landed", "disarmed", "az", "gap"]
                s = ready;
                in = ctrlHoverThrustTest.inputs(301);
                switch reason
                    case "landed"
                        in.landed = true;
                    case "disarmed"
                        in.armed = false;
                    case "az"
                        in.lpos.az = NaN;
                    case "gap"
                        in = ctrlHoverThrustTest.inputs(350);   % 1 s without a position
                end
                [out, s] = ctrlHoverThrustTest.step(in, s, p, q);
                testCase.verifyFalse(out.valid, reason);
                numbers = [out.hover_thrust, out.hover_thrust_var, out.accel_innov, out.accel_innov_var, ...
                    out.accel_innov_test_ratio, out.accel_noise_var];
                testCase.verifyTrue(all(isnan(numbers)), reason);
                testCase.verifyEqual([out.timestamp, out.timestamp_sample], [in.lpos.timestamp, uint64(0)], reason);
                in.lpos.timestamp = in.lpos.timestamp + 20000;
                in.landed = true;
                [again, s] = ctrlHoverThrustTest.step(in, s, p, q);
                testCase.verifyEqual(again.timestamp, out.timestamp, reason + ": only one message");
                expected = ready.hover;
                if reason == "disarmed"
                    expected = 0.6;
                    testCase.verifyEqual([s.hover_var, s.accel_var], [0.01, 5], "AbsTol", 1e-15);
                end
                testCase.verifyEqual(s.hover, expected, reason + ": kept in memory unless disarmed");
            end
        end

        function theGroundTeachesNothing(testCase)
            % Start on the ground, landed until tick 20, then the thrust rises while the ground still carries the vehicle.
            [~, p, q] = ctrlHoverThrustTest.start();
            s = ctrl.hoverThrustEstimatorInit(p, q, false);
            for k = 1:100
                in = ctrlHoverThrustTest.inputs(k, min(0.6, 0.006 * k), 0.6);
                in.lpos.az = 0;
                in.lpos.z = -0.24;
                in.landed = k <= 20;
                [out, s] = ctrlHoverThrustTest.step(in, s, p, q);
            end
            testCase.verifyEqual([s.hover, s.hover_var, s.accel_var], [0.6, 0.1^2, 5], "AbsTol", 0);
            testCase.verifyEqual(out.timestamp, uint64(0), "nothing published");
            in.lpos.timestamp = in.lpos.timestamp + 20000;
            in.thrust.timestamp = in.thrust.timestamp + 20000;
            in.att.timestamp = in.att.timestamp + 20000;
            in.lpos.z = -1.24;
            [~, s] = ctrlHoverThrustTest.step(in, s, p, q);
            testCase.verifyFalse(s.in_air, "1 m is not above 1 m");
            in.lpos.timestamp = in.lpos.timestamp + 20000;
            in.thrust.timestamp = in.thrust.timestamp + 20000;
            in.att.timestamp = in.att.timestamp + 20000;
            in.lpos.z = -1.25;
            [out, s] = ctrlHoverThrustTest.step(in, s, p, q);
            testCase.verifyTrue(s.in_air);
            testCase.verifyEqual(out.timestamp, in.lpos.timestamp);
            in.lpos.timestamp = in.lpos.timestamp + 20000;
            in.lpos.z = -0.5;
            [~, s] = ctrlHoverThrustTest.step(in, s, p, q);
            testCase.verifyTrue(s.in_air, "low flight stays in the air until landed");
        end

        function withoutALandedTickTheFirstHeightIsTheGround(testCase)
            % A start on a hill at z = -5, and a landing without a height: neither counts as in the air.
            [~, p, q] = ctrlHoverThrustTest.start();
            s = ctrl.hoverThrustEstimatorInit(p, q, false);
            heights = [NaN -5 -5.9 -7 -7 NaN -9 -9.9 -10.1];
            landed = [false false false false true true false false false];
            air = false(size(heights));
            for k = 1:numel(heights)
                in = ctrlHoverThrustTest.inputs(k);
                in.lpos.z = heights(k);
                in.landed = landed(k);
                [~, s] = ctrlHoverThrustTest.step(in, s, p, q);
                air(k) = s.in_air;
            end
            testCase.verifyEqual(air, logical([0 0 0 1 0 0 0 0 1]));
        end

        function theSamePositionAgainChangesNothing(testCase)
            [ready, p, q] = ctrlHoverThrustTest.converged();
            in = ctrlHoverThrustTest.inputs(300, 0.7, 0.55);
            [out, s] = ctrlHoverThrustTest.step(in, ready, p, q);
            testCase.verifyEqual(s, ready);
            testCase.verifyTrue(out.valid);
            in.landed = true;
            [~, s] = ctrlHoverThrustTest.step(in, ready, p, q);
            testCase.verifyFalse(s.in_air, "landed is read before, as in PX4");
            in = ctrlHoverThrustTest.inputs(301);
            in.lpos.z = -50;
            [~, s] = ctrlHoverThrustTest.step(in, s, p, q);
            testCase.verifyFalse(s.in_air, "the next height is that of the ground");
        end

        function aLargeVarianceEndsValidWithNumbers(testCase)
            % In flight the message keeps its numbers when only the variance ends valid.
            [s, p, q] = ctrlHoverThrustTest.converged();
            s.hover_var = 0.02;
            s.accel_var = 400;
            out = ctrlHoverThrustTest.step(ctrlHoverThrustTest.inputs(301, 0.55, 0.55), s, p, q);
            testCase.verifyGreaterThan(out.hover_thrust_var, 0.001);
            testCase.verifyFalse(out.valid);
            testCase.verifyTrue(isfinite(out.hover_thrust));
        end

        function groundHeightIsThatOfTheLastLanding(testCase)
            [~, p, q] = ctrlHoverThrustTest.start();
            s = ctrl.hoverThrustEstimatorInit(p, q, false);
            in = ctrlHoverThrustTest.inputs(1);
            in.landed = true;
            in.lpos.z = -5;
            [~, s] = ctrlHoverThrustTest.step(in, s, p, q);
            in = ctrlHoverThrustTest.inputs(2);
            in.lpos.z = -5.9;
            [~, s] = ctrlHoverThrustTest.step(in, s, p, q);
            testCase.verifyFalse(s.in_air);
            in = ctrlHoverThrustTest.inputs(3);
            in.lpos.z = -6.1;
            [~, s] = ctrlHoverThrustTest.step(in, s, p, q);
            testCase.verifyTrue(s.in_air);
        end

        function oldOrMissingSetpointsAreNotFused(testCase)
            % Old attitude, old thrust, the same thrust setpoint again, NaN thrust: the variance grows, nothing goes out.
            [ready, p, q] = ctrlHoverThrustTest.converged();
            for reason = ["attitude", "thrust", "repeated", "nan", "nan attitude"]
                in = ctrlHoverThrustTest.inputs(301);
                switch reason
                    case "attitude"
                        in.att.timestamp = in.lpos.timestamp - 20000;
                    case "thrust"
                        in.thrust.timestamp = in.lpos.timestamp - 20000;
                    case "repeated"
                        in.lpos.timestamp = ready.last_us + 10000;
                        in.thrust.timestamp = ready.thrust_us;
                        in.att.timestamp = in.lpos.timestamp;
                    case "nan"
                        in.thrust.xyz = NaN(3, 1);
                    case "nan attitude"
                        in.att.q = NaN(4, 1);
                end
                [out, s] = ctrlHoverThrustTest.step(in, ready, p, q);
                testCase.verifyEqual(out, ready.hover_thrust_estimate, reason + ": the last message stays");
                testCase.verifyEqual(s.hover, ready.hover, reason);
                testCase.verifyGreaterThan(s.hover_var, ready.hover_var, reason);
            end
        end

        function timeLimitsAreExact(testCase)
            % A run needs 1 ms < dt < 1 s, a setpoint and an attitude less than 20 ms old, at any time of the flight.
            [ready, p, q] = ctrlHoverThrustTest.converged();
            for start = uint64([6000000, 123456780, 999999980])
                for age = uint64([19999, 20000])
                    s = ready;
                    s.last_us = start;
                    in = ctrlHoverThrustTest.inputs(301);
                    in.lpos.timestamp = start + 20000;
                    in.att.timestamp = in.lpos.timestamp - age;
                    in.thrust.timestamp = in.lpos.timestamp - 2000;
                    out = ctrlHoverThrustTest.step(in, s, p, q);
                    testCase.verifyEqual(out.timestamp == in.lpos.timestamp, age < 20000, "age " + age);
                end
                for dt = uint64([1000, 1001, 999999, 1000000])
                    s = ready;
                    s.last_us = start;
                    in = ctrlHoverThrustTest.inputs(301);
                    in.lpos.timestamp = start + dt;
                    in.att.timestamp = in.lpos.timestamp;
                    in.thrust.timestamp = in.lpos.timestamp;
                    out = ctrlHoverThrustTest.step(in, s, p, q);
                    testCase.verifyEqual(out.valid, dt > 1000 && dt < 1000000, "dt " + dt);
                end
            end
        end

        function limitsFollowTheParameters(testCase)
            % MPC_THR_HOVER, range -> lower and upper limit: [0.1, 0.8] and [0.2, 0.9] bound them.
            cases = [0.6 0.2 0.4 0.8; 0.15 0.2 0.1 0.35; 0.8 0.4 0.4 0.9];
            for i = 1:size(cases, 1)
                for side = [1 2]
                    p = struct("MPC_THR_HOVER", cases(i, 1));
                    [~, p, q] = ctrlHoverThrustTest.start(p);
                    q.HTE_THR_RANGE = cases(i, 2);
                    s = ctrl.hoverThrustEstimatorInit(p, q, true);
                    truth = [0.8 * cases(i, 3), 1.2 * cases(i, 4)];
                    for k = 1:500
                        in = ctrlHoverThrustTest.inputs(k, truth(side), truth(side));
                        [out, s] = ctrlHoverThrustTest.step(in, s, p, q);
                    end
                    testCase.verifyEqual(out.hover_thrust, cases(i, 2 + side), "AbsTol", 1e-12, "case " + i + " side " + side);
                end
            end
        end

        function aWrongStartValueIsLeftWithinASecond(testCase)
            % Take-off: MPC_THR_HOVER is wrong by 0.1 on either side, the first fusion is at k = 1. Times to 95 % and to a
            % variance below 0.001 from the unmodified PX4 class at each period: 10 ms is EKF2_PREDICT_US, the period of
            % vehicle_local_position in PX4, 20 ms is the period here. valid follows 2 s after the variance.
            cases = [0.5 10000 0.39 0.13; 0.7 10000 0.31 0.19; 0.5 20000 0.72 0.24; 0.7 20000 0.58 0.36];
            for c = cases.'
                [s, p, q] = ctrlHoverThrustTest.start(struct("MPC_THR_HOVER", c(1)));
                in = ctrlHoverThrustTest.inputs(1);
                t95 = NaN;
                tValid = NaN;
                for k = 1:(3e6 / c(2))
                    in.lpos.timestamp = uint64(k * c(2));
                    in.att.timestamp = in.lpos.timestamp - 2000;
                    in.thrust.timestamp = in.lpos.timestamp - 2000;
                    [out, s] = ctrlHoverThrustTest.step(in, s, p, q);
                    t_s = (k - 1) * c(2) * 1e-6;
                    if isnan(t95) && (out.hover_thrust - c(1)) / (0.6 - c(1)) >= 0.95
                        t95 = t_s;
                    end
                    if isnan(tValid) && out.valid
                        tValid = t_s;
                    end
                end
                label = "MPC_THR_HOVER " + c(1) + ", period " + c(2) + " us";
                testCase.verifyLessThan(t95, 1, label);
                testCase.verifyEqual([t95 tValid], [c(3), c(4) + 2], "AbsTol", 1.01e-6 * c(2), label);
            end
        end

        function aLongHoverIsForgottenAtTheRateOfPx4(testCase)
            % After 120 s at 0.6 the hover thrust steps by 5 %. The unmodified PX4 class follows 63 % of it after 17.3 s and
            % 95 % after 53.0 s (single precision, so within 0.2 s here).
            [s, p, q] = ctrlHoverThrustTest.start();
            followed = zeros(1, 3000);
            valid = false(1, 3000);
            in = ctrlHoverThrustTest.inputs(1);
            for k = 1:9000
                in.lpos.timestamp = uint64(k * 20000);
                in.att.timestamp = in.lpos.timestamp - 2000;
                in.thrust.timestamp = in.lpos.timestamp - 2000;
                in.thrust.xyz(3) = -0.6 - 0.03 * (k > 6000);   % calm: az stays 0
                [out, s] = ctrlHoverThrustTest.step(in, s, p, q);
                if k == 6000
                    before = out.hover_thrust;
                elseif k > 6000
                    followed(k - 6000) = (out.hover_thrust - before) / (0.63 - before);
                    valid(k - 6000) = out.valid;
                end
            end
            testCase.verifyTrue(all(valid), "stays valid through the step");
            testCase.verifyEqual([find(followed >= 0.632, 1), find(followed >= 0.95, 1)] * 0.02, [17.3 53.0], "AbsTol", 0.2);
        end

        function outputIsTheBus(testCase)
            zero = px4test.busStruct("HoverThrustEstimate");
            [s, p, q] = ctrlHoverThrustTest.start();
            testCase.verifyEqual(s.hover_thrust_estimate, zero);
            in = ctrlHoverThrustTest.inputs(1);
            out = ctrlHoverThrustTest.step(in, s, p, q);
            testCase.verifyEqual(string(fieldnames(out)), string(fieldnames(zero)));
            testCase.verifyEqual(structfun(@(x) string(class(x)), out), structfun(@(x) string(class(x)), zero));
            testCase.verifyEqual([out.timestamp, out.timestamp_sample], [uint64(20000), uint64(18000)]);
        end

        function defaultsAreThoseOfPx4(testCase)
            q = hover_thrust_params().hover_thrust_params;
            testCase.verifyEqual([q.HTE_HT_NOISE q.HTE_ACC_GATE q.HTE_HT_ERR_INIT q.HTE_VXY_THR q.HTE_VZ_THR q.HTE_THR_RANGE], ...
                [0.0036 3 0.1 10 2 0.2]);
        end

        function badInputIsRejected(testCase)
            [s, p, q] = ctrlHoverThrustTest.start();
            bad = @(name, value) setfield(ctrlHoverThrustTest.inputs(1), name, value);
            for in = {bad("landed", 1), bad("armed", [true true]), bad("unallocated", zeros(1, 3)), bad("lpos", struct()), ...
                    bad("att", struct("timestamp", uint64(0), "q", ones(1, 4))), bad("thrust", struct("xyz", zeros(3, 1)))}
                testCase.verifyError(@() ctrlHoverThrustTest.step(in{1}, s, p, q), "ctrl:input");
            end
            testCase.verifyError(@() ctrl.hoverThrustEstimatorInit(p, q, 1), "ctrl:input");
            testCase.verifyError(@() ctrl.hoverThrustEstimatorInit(struct(), q, true), "ctrl:params");
            for name = ["HTE_HT_NOISE", "HTE_ACC_GATE", "HTE_HT_ERR_INIT", "HTE_VXY_THR", "HTE_VZ_THR", "HTE_THR_RANGE"]
                wrong = q;
                wrong.(name) = NaN;
                testCase.verifyError(@() ctrl.hoverThrustEstimatorInit(p, wrong, true), "ctrl:params", name);
            end
            wrong = q;
            wrong.HTE_ACC_GATE = 0;
            testCase.verifyError(@() ctrl.hoverThrustEstimatorInit(p, wrong, true), "ctrl:params");
        end
    end

    methods (Static, Access = private)
        function [s, p, q] = start(p)
            if nargin < 1
                p = struct("MPC_THR_HOVER", 0.6);
            end
            q = hover_thrust_params().hover_thrust_params;
            s = ctrl.hoverThrustEstimatorInit(p, q, true);
        end

        function [s, p, q] = converged()
            [s, p, q] = ctrlHoverThrustTest.start();
            for k = 1:300
                [out, s] = ctrlHoverThrustTest.step(ctrlHoverThrustTest.inputs(k, 0.55, 0.55), s, p, q);
            end
            assert(out.valid);
        end

        function in = inputs(k, thrust, hover)
            % Tick k with the upward thrust and the true hover thrust (default 0.6 both).
            if nargin < 2
                thrust = 0.6;
                hover = 0.6;
            end
            persistent bus   % reading the bus definitions takes far longer than a tick
            if isempty(bus)
                bus = struct("lpos", px4test.busStruct("VehicleLocalPosition"), "att", px4test.busStruct("VehicleAttitude"), ...
                    "thrust", px4test.busStruct("VehicleThrustSetpoint"));
            end
            now = uint64(k * 20000);
            lpos = bus.lpos;
            lpos.timestamp = now;
            lpos.z = -10;
            lpos.az = -9.80665 * (thrust / hover - 1);
            att = bus.att;
            att.timestamp = now - 2000;
            att.q = [1; 0; 0; 0];
            setpoint = bus.thrust;
            setpoint.timestamp = now - 2000;
            setpoint.xyz = [0; 0; -thrust];
            in = struct("lpos", lpos, "att", att, "thrust", setpoint, "unallocated", zeros(3, 1), "landed", false, "armed", true);
        end

        function [out, s] = step(in, s, p, q)
            [out, s] = ctrl.hoverThrustEstimator(in.lpos, in.att, in.thrust, in.unallocated, in.landed, in.armed, s, p, q);
        end
    end
end
