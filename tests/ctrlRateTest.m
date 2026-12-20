classdef ctrlRateTest < matlab.unittest.TestCase
    % Body-rate controller (issue #52): ctrl.rateControl, rateControlInit, saturationFlags against PX4 v1.18.0
    % (src/lib/rate_control/rate_control.cpp, MulticopterRateControl.cpp). Parameters are the PX4 defaults of
    % config/ctrl/px4_default_gains.m: P 0.15 / 0.15 / 0.2, I 0.2 / 0.2 / 0.1, D 0.003 / 0.003 / 0, K 1, integrator
    % limit 0.3, MC_YAW_TQ_CUTOFF 2 Hz. Expected numbers are hand calculations from the formulas in the issue.

    properties (Constant)
        Dt = 0.002;   % s, rate group G1
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tests", "config/ctrl"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function pTermOnRollError(testCase)
            [tau, ~] = ctrlRateTest.step([0.1; 0; 0], zeros(3, 1));
            testCase.verifyEqual(tau, [0.015; 0; 0], "AbsTol", 1e-12);
        end

        function pTermOnEveryAxis(testCase)
            [tau, ~] = ctrlRateTest.step([0.1; -0.2; 0.3], zeros(3, 1), "Landed", true);
            alpha = ctrlRateTest.Dt / (1 / (2 * pi * 2) + ctrlRateTest.Dt);
            testCase.verifyEqual(tau, [0.015; -0.03; alpha * 0.06], "AbsTol", 1e-12, ...
                "P = 0.15, 0.15, 0.2 times the error; yaw through the first filter step");
        end

        function derivativeUsesAngularAccelerationWithMinusSign(testCase)
            [tau, ~] = ctrlRateTest.step(zeros(3, 1), zeros(3, 1), "Accel", [10; -20; 30]);
            testCase.verifyEqual(tau, [-0.03; 0.06; 0], "AbsTol", 1e-12, "-D * accel, D = 0.003, 0.003, 0");
        end

        function feedForwardAddsGainTimesSetpoint(testCase)
            p = ctrlRateTest.params();
            p.MC_PITCHRATE_FF = 0.5;
            [tau, ~] = ctrlRateTest.step([0; 2; 0], [0; 2; 0], "P", p);   % zero error
            testCase.verifyEqual(tau, [0; 1; 0], "AbsTol", 1e-12);
        end

        function gainKScalesPAndIAndD(testCase)
            p = ctrlRateTest.params();
            p.MC_ROLLRATE_K = 2;
            [tau, s] = ctrlRateTest.step([0.1; 0; 0], zeros(3, 1), "P", p, "Accel", [10; 0; 0]);
            testCase.verifyEqual(tau(1), 0.3 * 0.1 - 0.006 * 10, "AbsTol", 1e-12, "(K P) e - (K D) accel");
            testCase.verifyEqual(s.rate_int(1), 0.4 * 0.1 * ctrlRateTest.Dt * ctrlRateTest.iFactor(0.1), "RelTol", 1e-12);
        end

        function everyAxisUsesItsOwnGains(testCase)
            % Distinct values per axis (P, I, D, FF, K, limit), so that a swapped or copied parameter name shows.
            p = ctrlRateTest.params();
            p.MC_ROLLRATE_P = 0.1;  p.MC_PITCHRATE_P = 0.2;  p.MC_YAWRATE_P = 0.3;
            p.MC_ROLLRATE_I = 0.4;  p.MC_PITCHRATE_I = 0.5;  p.MC_YAWRATE_I = 0.6;
            p.MC_ROLLRATE_D = 0.01; p.MC_PITCHRATE_D = 0.02; p.MC_YAWRATE_D = 0.03;
            p.MC_ROLLRATE_FF = 0.7; p.MC_PITCHRATE_FF = 0.8; p.MC_YAWRATE_FF = 0.9;
            p.MC_ROLLRATE_K = 1;    p.MC_PITCHRATE_K = 2;    p.MC_YAWRATE_K = 3;
            p.MC_RR_INT_LIM = 0.01; p.MC_PR_INT_LIM = 0.02;  p.MC_YR_INT_LIM = 0.03;
            [tau, s] = ctrlRateTest.step([1; 1; 1], zeros(3, 1), "P", p, "Accel", [1; 1; 1], "Landed", true);
            alpha = ctrlRateTest.Dt / (1 / (2 * pi * 2) + ctrlRateTest.Dt);
            testCase.verifyEqual(tau(1:2), [0.1 - 0.01 + 0.7; 2 * 0.2 - 2 * 0.02 + 0.8], "AbsTol", 1e-12);
            testCase.verifyEqual(tau(3), alpha * (3 * 0.3 - 3 * 0.03 + 0.9), "AbsTol", 1e-12);
            [~, s] = ctrlRateTest.step([1; 1; 1], zeros(3, 1), "P", p, "State", s);   % integrate, not landed
            [~, s1] = ctrlRateTest.step([1; 1; 1], zeros(3, 1), "P", p);              % one step from zero state
            testCase.verifyEqual(s1.rate_int, ctrlRateTest.iFactor(1) * [1 * 0.4; 2 * 0.5; 3 * 0.6] * ctrlRateTest.Dt, "RelTol", 1e-12, ...
                "K I per axis");
            for k = 1:200
                [~, s] = ctrl.rateControl([1; 1; 1], zeros(3, 1), zeros(3, 1), false, false(3, 1), false(3, 1), s, p, ctrlRateTest.Dt);
            end
            testCase.verifyEqual(s.rate_int, [0.01; 0.02; 0.03], "AbsTol", 1e-12, "each axis stops at its own limit");
        end

        function integratorFirstStep(testCase)
            [~, s] = ctrlRateTest.step([0.1; 0; 0], zeros(3, 1));
            testCase.verifyEqual(s.rate_int(1), 3.9992e-5, "AbsTol", 1e-9);
            testCase.verifyEqual(s.rate_int(1), 0.2 * 0.1 * 0.002 * (1 - (0.1 / (400 * pi / 180))^2), "RelTol", 1e-12);
            testCase.verifyEqual(s.rate_int(2:3), zeros(2, 1));
        end

        function torqueUsesTheIntegratorBeforeThisStepsUpdate(testCase)
            s0 = ctrlRateTest.init();
            s0.rate_int = [0.05; -0.02; 0.01];
            [tau, s1] = ctrlRateTest.step([0.1; 0; 0], zeros(3, 1), "State", s0, "Landed", false);
            alpha = ctrlRateTest.Dt / (1 / (2 * pi * 2) + ctrlRateTest.Dt);
            testCase.verifyEqual(tau, [0.015 + 0.05; -0.02; alpha * 0.01], "AbsTol", 1e-12, ...
                "tau = P e + i, with i the value from before the update (yaw passes the low-pass from 0)");
            testCase.verifyNotEqual(s1.rate_int(1), 0.05);
        end

        function integratorFactorShrinksWithLargeErrors(testCase)
            % e = rad(200): factor 1 - (200/400)^2 = 0.75; e = rad(400): 0; e = rad(500): max(0, 1 - 1.5625) = 0.
            for e = deg2rad([200 400 500])
                [~, s] = ctrlRateTest.step([e; 0; 0], zeros(3, 1), "P", ctrlRateTest.params("MC_RR_INT_LIM", 100));
                testCase.verifyEqual(s.rate_int(1), 0.2 * e * ctrlRateTest.Dt * max(0, 1 - (e / deg2rad(400))^2), ...
                    "AbsTol", 1e-15);
            end
            [~, s] = ctrlRateTest.step([deg2rad(500); 0; 0], zeros(3, 1));
            testCase.verifyEqual(s.rate_int(1), 0, "the factor is clamped at 0, never negative");
        end

        function integratorClampsAtIntLim(testCase)
            s = ctrlRateTest.init();
            p = ctrlRateTest.params();
            for k = 1:5000   % 10 s of e = 1 rad/s on roll, pitch (negative) and yaw
                [~, s] = ctrl.rateControl([1; -1; 1], zeros(3, 1), zeros(3, 1), false, false(3, 1), false(3, 1), s, p, ctrlRateTest.Dt);
            end
            testCase.verifyEqual(s.rate_int, [0.3; -0.3; 0.3], "AbsTol", 1e-12);
        end

        function integratorFrozenWhenLanded(testCase)
            s0 = ctrlRateTest.init();
            s0.rate_int = [0.01; 0.02; -0.03];
            [~, s1] = ctrlRateTest.step([1; 1; 1], zeros(3, 1), "State", s0, "Landed", true);
            testCase.verifyEqual(s1.rate_int, s0.rate_int);
        end

        function saturationBlocksWindup(testCase)
            s0 = ctrlRateTest.init();
            s0.rate_int = [0.1; 0.1; 0.1];
            % positive saturation on x: e > 0 pushes into it (frozen), y has no flag (integrates), z flagged negative with e > 0 (integrates)
            [~, s1] = ctrlRateTest.step([0.5; 0.5; 0.5], zeros(3, 1), "State", s0, "SatPos", [true; false; false], "SatNeg", [false; false; true]);
            testCase.verifyEqual(s1.rate_int(1), 0.1, "x frozen");
            testCase.verifyGreaterThan(s1.rate_int(2), 0.1);
            testCase.verifyGreaterThan(s1.rate_int(3), 0.1);
            % the same flag lets the integrator unwind: e < 0 with positive saturation
            [~, s2] = ctrlRateTest.step([-0.5; 0; 0], zeros(3, 1), "State", s0, "SatPos", [true; false; false]);
            testCase.verifyLessThan(s2.rate_int(1), 0.1);
            % negative saturation freezes e < 0 and passes e > 0
            [~, s3] = ctrlRateTest.step([-0.5; 0.5; 0], zeros(3, 1), "State", s0, "SatNeg", [true; true; false]);
            testCase.verifyEqual(s3.rate_int(1), 0.1, "negative saturation, e < 0: frozen");
            testCase.verifyGreaterThan(s3.rate_int(2), 0.1, "negative saturation, e > 0: integrates");
        end

        function saturationFlagsFollowTheSignOfUnallocatedTorque(testCase)
            [pos, neg] = ctrl.saturationFlags([0.2; -0.3; 0], false);
            testCase.verifyEqual(pos, [true; false; false]);
            testCase.verifyEqual(neg, [false; true; false]);
            [pos, neg] = ctrl.saturationFlags([0.2; -0.3; 0], true);
            testCase.verifyEqual([pos; neg], false(6, 1), "achieved: nothing is saturated, whatever the residual");
            e = double(eps("single"));
            [pos, neg] = ctrl.saturationFlags([1e-7; -1e-7; e], false);
            testCase.verifyEqual([pos; neg], false(6, 1), "residuals up to FLT_EPSILON (strict inequality) are not saturation");
            [pos, neg] = ctrl.saturationFlags([2e-7; -2e-7; 0], false);
            testCase.verifyEqual([pos; neg], [true; false; false; false; true; false], "just above FLT_EPSILON they are");
        end

        function yawTorqueLowPass(testCase)
            % Yaw error step 1 rad/s -> unfiltered P torque 0.2 (landed: integrator frozen). AlphaFilter, alpha = dt / (tau + dt),
            % tau = 1 / (2 pi 2 Hz) = 79.577 ms: after n steps y = 0.2 (1 - (1 - alpha)^n).
            s = ctrlRateTest.init();
            p = ctrlRateTest.params();
            y = zeros(100, 1);
            for k = 1:100
                [tau, s] = ctrl.rateControl([0; 0; 1], zeros(3, 1), zeros(3, 1), true, false(3, 1), false(3, 1), s, p, ctrlRateTest.Dt);
                y(k) = tau(3);
            end
            alpha = ctrlRateTest.Dt / (1 / (2 * pi * 2) + ctrlRateTest.Dt);
            testCase.verifyEqual(y, 0.2 * (1 - (1 - alpha) .^ (1:100)'), "AbsTol", 1e-12);
            k632 = find(y >= 0.632 * 0.2, 1);
            tCross = (k632 - 1 + (0.632 * 0.2 - y(k632 - 1)) / (y(k632) - y(k632 - 1))) * ctrlRateTest.Dt;
            testCase.verifyEqual(tCross, 0.0796, "AbsTol", 0.002, "63.2 % at one time constant");
            testCase.verifyEqual(s.yaw_torque_filtered, y(end), "the filter state is the last output");
        end

        function rollAndPitchTorqueAreNotFiltered(testCase)
            [tau, ~] = ctrlRateTest.step([1; 1; 1], zeros(3, 1), "Landed", true);
            testCase.verifyEqual(tau(1:2), [0.15; 0.15], "AbsTol", 1e-12);
            testCase.verifyLessThan(tau(3), 0.2 * 0.03, "yaw: alpha = 0.0245 of 0.2");
        end

        function zeroYawCutoffDisablesTheFilter(testCase)
            p = ctrlRateTest.params("MC_YAW_TQ_CUTOFF", 0);
            [tau, ~] = ctrlRateTest.step([0; 0; 1], zeros(3, 1), "P", p, "Landed", true);
            testCase.verifyEqual(tau(3), 0.2, "AbsTol", 1e-12, "tau = 0: alpha = dt / dt = 1");
        end

        function dtIsClampedBetween125usAnd20ms(testCase)
            p = ctrlRateTest.params();
            [~, sLow] = ctrlRateTest.step([0.1; 0; 0], zeros(3, 1), "Dt", 1e-6);
            [~, sRef] = ctrlRateTest.step([0.1; 0; 0], zeros(3, 1), "Dt", 0.000125);
            testCase.verifyEqual(sLow, sRef, "dt 1 us acts as 125 us");
            [~, sHigh] = ctrlRateTest.step([0.1; 0; 0], zeros(3, 1), "Dt", 1);
            [~, sRef] = ctrlRateTest.step([0.1; 0; 0], zeros(3, 1), "Dt", 0.02);
            testCase.verifyEqual(sHigh, sRef, "dt 1 s acts as 20 ms");
            testCase.verifyEqual(sRef.rate_int(1), 0.2 * 0.1 * 0.02 * ctrlRateTest.iFactor(0.1), "RelTol", 1e-12);
            testCase.verifyEqual(p.MC_ROLLRATE_P, 0.15);
        end

        function initGivesZeroState(testCase)
            s = ctrlRateTest.init();
            testCase.verifyEqual(s.rate_int, zeros(3, 1));
            testCase.verifyEqual(s.yaw_torque_filtered, 0);
        end

        function resetIntegralZeroesOnlyTheIntegrator(testCase)
            % PX4 RateControl::resetIntegral on disarm: the yaw torque filter is never reset.
            [~, s] = ctrlRateTest.step([0.1; -0.2; 0.3], zeros(3, 1));
            testCase.verifyNotEqual(s.rate_int, zeros(3, 1));
            testCase.verifyNotEqual(s.yaw_torque_filtered, 0);
            r = ctrl.rateControlResetIntegral(s);
            testCase.verifyEqual(r.rate_int, zeros(3, 1));
            testCase.verifyEqual(r.yaw_torque_filtered, s.yaw_torque_filtered);
            testCase.verifyEqual(fieldnames(r), fieldnames(s));
        end

        function sameInputsGiveBitIdenticalOutputs(testCase)
            [t1, s1] = ctrlRateTest.step([0.3; -0.2; 0.1], [0.1; 0.1; -0.1], "Accel", [1; 2; 3]);
            [t2, s2] = ctrlRateTest.step([0.3; -0.2; 0.1], [0.1; 0.1; -0.1], "Accel", [1; 2; 3]);
            testCase.verifyEqual(t1, t2);
            testCase.verifyEqual(s1, s2);
        end

        function badInputIsRejected(testCase)
            p = ctrlRateTest.params();
            s = ctrlRateTest.init();
            z = zeros(3, 1); f = false(3, 1);
            testCase.verifyError(@() ctrl.rateControl([0; 0], z, z, false, f, f, s, p, 0.002), "ctrl:input");
            testCase.verifyError(@() ctrl.rateControl([0; 0; NaN], z, z, false, f, f, s, p, 0.002), "ctrl:input");
            testCase.verifyError(@() ctrl.rateControl(z, single(z), z, false, f, f, s, p, 0.002), "ctrl:input");
            testCase.verifyError(@() ctrl.rateControl(z, z, [Inf; 0; 0], false, f, f, s, p, 0.002), "ctrl:input");
            testCase.verifyError(@() ctrl.rateControl(z, z, z, 1, f, f, s, p, 0.002), "ctrl:input");
            testCase.verifyError(@() ctrl.rateControl(z, z, z, false, [1; 0; 0], f, s, p, 0.002), "ctrl:input");
            testCase.verifyError(@() ctrl.rateControl(z, z, z, false, f, true(2, 1), s, p, 0.002), "ctrl:input");
            testCase.verifyError(@() ctrl.rateControl(z, z, z, false, f, f, s, p, 0), "ctrl:input");
            testCase.verifyError(@() ctrl.rateControl(z, z, z, false, f, f, s, p, NaN), "ctrl:input");
            testCase.verifyError(@() ctrl.rateControl(z, z, z, false, f, f, s, p, [0.002 0.002]), "ctrl:input");
            bad = s; bad.rate_int = [0; 0];
            testCase.verifyError(@() ctrl.rateControl(z, z, z, false, f, f, bad, p, 0.002), "ctrl:input");
            bad = s; bad.yaw_torque_filtered = NaN;
            testCase.verifyError(@() ctrl.rateControl(z, z, z, false, f, f, bad, p, 0.002), "ctrl:input");
            bad = rmfield(s, "rate_int");
            testCase.verifyError(@() ctrl.rateControl(z, z, z, false, f, f, bad, p, 0.002), "ctrl:input");
            testCase.verifyError(@() ctrl.rateControl(z, z, z, false, f, f, s, rmfield(p, "MC_YAWRATE_D"), 0.002), "ctrl:params");
            q = p; q.MC_RR_INT_LIM = -0.1;
            testCase.verifyError(@() ctrl.rateControl(z, z, z, false, f, f, s, q, 0.002), "ctrl:params");
            q = p; q.MC_ROLLRATE_P = NaN;
            testCase.verifyError(@() ctrl.rateControl(z, z, z, false, f, f, s, q, 0.002), "ctrl:params");
            q = p; q.MC_YAW_TQ_CUTOFF = -1;
            testCase.verifyError(@() ctrl.rateControl(z, z, z, false, f, f, s, q, 0.002), "ctrl:params");
            testCase.verifyError(@() ctrl.rateControlInit(rmfield(p, "MC_YR_INT_LIM")), "ctrl:params");
            testCase.verifyError(@() ctrl.saturationFlags([0; 0], false), "ctrl:input");
            testCase.verifyError(@() ctrl.saturationFlags([0; 0; 0], 1), "ctrl:input");
        end
    end

    methods (Static, Access = private)
        function p = params(varargin)
            p = px4_default_gains().px4_default_gains;
            for k = 1:2:numel(varargin)
                p.(varargin{k}) = varargin{k + 1};
            end
        end

        function s = init()
            s = ctrl.rateControlInit(ctrlRateTest.params());
        end

        function f = iFactor(e)
            f = max(0, 1 - (e / deg2rad(400))^2);
        end

        function [tau, s] = step(rates_sp, rates, varargin)
            % One call with defaults: not landed, no saturation, zero acceleration, fresh state, dt 0.002.
            o = struct("P", ctrlRateTest.params(), "Accel", zeros(3, 1), "Landed", false, "SatPos", false(3, 1), ...
                "SatNeg", false(3, 1), "State", [], "Dt", ctrlRateTest.Dt);
            for k = 1:2:numel(varargin)
                o.(varargin{k}) = varargin{k + 1};
            end
            if isempty(o.State)
                o.State = ctrl.rateControlInit(o.P);
            end
            [tau, s] = ctrl.rateControl(rates_sp, rates, o.Accel, o.Landed, o.SatPos, o.SatNeg, o.State, o.P, o.Dt);
        end
    end
end
