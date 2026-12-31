classdef evalRateLoopMarginsTest < matlab.unittest.TestCase
    % Phase margin and crossover of the body-rate loop at hover (issue #383): eval.loopMargins, eval.rateLoopMargins.
    % The independent measurement flies tools/run_loop.m at hover with the rate loop alone. An extra row of the schedule table adds small
    % sines d to the torque setpoint c between controller and allocator, u = c + d. In steady state the open loop at each of these
    % frequencies is -C / U, whatever happens in between: nothing of the linear model enters.

    properties (Constant)
        Settle_s = 5;
        Window_s = 5;   % whole periods of every test frequency (multiples of 0.2 Hz)
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tools", "config/vehicle", "config/alloc", "config/ctrl", "config/estimator", "config/profiles", ...
                    "config/env", "config/power"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function knownLoopWithLagAndDelay(testCase)
            % L = K exp(-s T) / (s (1 + s tau)): |L| = 1 at w^2 = (sqrt(1 + 4 K^2 tau^2) - 1) / (2 tau^2), margin 90 deg - atan(w tau) - w T.
            K = 20; tau = 0.035; T = 0.004;
            loop = @(f) K * exp(-2i * pi * f * T) ./ (2i * pi * f .* (1 + 2i * pi * f * tau));
            f = logspace(-1, 2, 60)';
            [fc, pm, fp, gm] = eval.loopMargins(f, loop(f), loop);
            w = sqrt((sqrt(1 + 4 * K^2 * tau^2) - 1) / (2 * tau^2));
            testCase.verifyEqual(fc, w / (2 * pi), "RelTol", 1e-9);
            testCase.verifyEqual(pm, 90 - atand(w * tau) - rad2deg(w * T), "AbsTol", 1e-7);
            wp = fzero(@(x) atan(x * tau) + x * T - pi / 2, [10 300]);
            testCase.verifyEqual(fp, wp / (2 * pi), "RelTol", 1e-9);
            testCase.verifyEqual(gm, 20 * log10(wp * sqrt(1 + (wp * tau)^2) / K), "AbsTol", 1e-7);
        end

        function unstableLoopHasANegativeMargin(testCase)
            loop = @(f) 100 * exp(-2i * pi * f * 0.03) ./ (2i * pi * f);   % w = 100 rad/s, margin 90 deg - 3 rad
            f = logspace(-1, 2, 200)';
            [fc, pm, fp, gm] = eval.loopMargins(f, loop(f), loop);
            testCase.verifyEqual([fc, pm], [100 / (2 * pi), 90 - rad2deg(3)], "RelTol", 1e-9);
            w = pi / 2 / 0.03;   % phase -180 deg there; the gain has to fall by 100 / w
            testCase.verifyEqual([fp, gm], [w / (2 * pi), 20 * log10(w / 100)], "RelTol", 1e-9);
        end

        function severalCrossoversGiveTheSmallestMargin(testCase)
            % An integrator with a light resonance at 100 rad/s crosses 1 three times, last above the resonance, where the phase is lowest.
            loop = @(f) 10 ./ (2i * pi * f) ./ (1 + 2 * 0.02 * (2i * pi * f / 100) + (2i * pi * f / 100) .^ 2);
            f = logspace(-1, 2, 3000)';
            [fc, pm] = eval.loopMargins(f, loop(f), loop);
            testCase.verifyGreaterThan(fc, 100 / (2 * pi));
            testCase.verifyEqual(abs(loop(fc)), 1, "AbsTol", 1e-9);
            testCase.verifyEqual(pm, rad2deg(angle(-loop(fc))), "AbsTol", 1e-9);
            testCase.verifyLessThan(pm, -45);
        end

        function theGainMarginIsTheOneClosestToZero(testCase)
            % A pure delay of 10 ms with a gain that rises: real and negative at 50, 150, 250 Hz, gain margins 20 log10(5 [3 1.5 1.2]).
            f = (10:2:280)';
            loop = @(x) exp(-2i * pi * x * 0.01) ./ (5 * interp1([1 50 150 250 300], [3 3 1.5 1.2 1.2], x));
            [~, ~, fp, gm] = eval.loopMargins(f, loop(f), loop);
            testCase.verifyEqual([fp, gm], [250, 20 * log10(6)], "RelTol", 1e-9);
        end

        function noCrossoverGivesNaN(testCase)
            loop = @(f) 0.5 ./ (1 + 1i * f);
            f = logspace(-1, 2, 50)';
            [fc, pm, fp, gm] = eval.loopMargins(f, loop(f), loop);
            testCase.verifyEqual([fc, pm, fp, gm], NaN(1, 4));
            loop = @(f) 2 * (f - 2) + 0i;   % a zero between two points with a gain above 1
            fc = eval.loopMargins([1; 2; 3], loop([1; 2; 3]), loop);
            testCase.verifyEqual(abs(loop(fc)), 1, "AbsTol", 1e-9);
        end

        function marginsOfTheGainSets(testCase)
            % Values of a separate implementation in Python (same equations, written before this function): roll, pitch, yaw.
            sets = {"px4",   "motor_params_lag_35ms", 0, [3.60 3.60 0.39], [61.3 61.3 61.3]
                    "px4",   "motor_params_lag_65ms", 0, [2.87 2.87 0.39], [47.3 47.3 57.2]
                    "tuned", "motor_params_lag_35ms", 3, [4.20 4.20 0.96], [60.7 60.7 62.3]
                    "tuned", "motor_params_lag_65ms", 3, [3.24 3.24 0.92], [46.9 46.9 54.0]};
            for row = sets'
                [p, k] = evalRateLoopMarginsTest.setup(evalRateLoopMarginsTest.cfg(row{1}, row{2}, row{3}));
                m = eval.rateLoopMargins(p, k.gains);
                name = row{1} + " " + row{2};
                testCase.verifyEqual(m.crossover_hz, row{4}, "AbsTol", 0.006, name);
                testCase.verifyEqual(m.phase_margin_deg, row{5}, "AbsTol", 0.06, name);
                testCase.verifyTrue(m.exact, name);
            end
        end

        function rollAndPitchKeepTheirPhaseMargin(testCase)
            % Pass limits, Owner 2026-12-31 (#383, proposed in #357): at least 45 deg with a motor lag of 35 ms and 30 deg with 65 ms, for the
            % PX4 defaults and the tuned setup. Never loosened to pass (AGENTS.md rule 15). Yaw has no limit.
            limits = {"motor_params_lag_35ms", 45; "motor_params_lag_65ms", 30};
            for limit = limits'
                for set = ["px4", "tuned"]
                    [p, k] = evalRateLoopMarginsTest.setup(evalRateLoopMarginsTest.cfg(set, limit{1}, 3 * (set == "tuned")));
                    margin = eval.rateLoopMargins(p, k.gains).phase_margin_deg(1:2);
                    testCase.verifyGreaterThanOrEqual(margin, limit{2}, set + " " + limit{1});   % NaN fails too
                end
            end
        end

        function followsTheParametersAndTheGrid(testCase)
            cfg = evalRateLoopMarginsTest.cfg("px4", "motor_params_lag_35ms", 0);
            [p, k] = evalRateLoopMarginsTest.setup(cfg);
            f = [0.5; 3; 20];
            [m, r] = eval.rateLoopMargins(p, k.gains, f);
            testCase.verifyEqual(r.frequency_hz, f);
            testCase.verifySize(r.loop, [3 3]);
            for change = ["MC_ROLLRATE_K", "delay", "lag"]   % each lowers the roll margin
                q = p; g = k.gains;
                switch change
                    case "MC_ROLLRATE_K", g.MC_ROLLRATE_K = 2;
                    case "delay", q.propulsion.command_delay_s = 0.01;
                    case "lag", q.propulsion.time_constant_down_s = 0.065;
                end
                testCase.verifyLessThan(eval.rateLoopMargins(q, g).phase_margin_deg(1), m.phase_margin_deg(1) - 3, change);
            end
            g = k.gains;
            g.MC_YAWRATE_P = 0; g.MC_YAWRATE_I = 0;
            m = eval.rateLoopMargins(p, g);
            testCase.verifyEqual([m.crossover_hz(3), m.phase_margin_deg(3), m.phase_crossover_hz(3), m.gain_margin_db(3)], NaN(1, 4), "an open yaw loop has no crossover");
            q = p;   % the same with axes that act on each other: the open axis stays exactly 0
            q.rotor(1).axis_frd = [0.05; 0.02; -sqrt(1 - 0.05^2 - 0.02^2)];
            [m, r] = eval.rateLoopMargins(q, g);
            testCase.verifyTrue(all(r.loop(:, 3) == 0) && any(r.loop(:, 1) ~= 0), "exactly 0");
            testCase.verifyEqual([m.phase_crossover_hz(3), m.gain_margin_db(3)], NaN(1, 2));
            g = k.gains;
            g.MC_RR_INT_LIM = 0;
            h = k.gains;
            h.MC_ROLLRATE_I = 0;
            testCase.verifyEqual(eval.rateLoopMargins(p, g), eval.rateLoopMargins(p, h), "a limit of 0 switches the integral off");
            q = p;
            q.propulsion.level.propeller = propulsion.PropellerModel.gzFull;
            testCase.verifyFalse(eval.rateLoopMargins(q, k.gains).exact, "drag of the propeller is not in the model");
            [p, k] = evalRateLoopMarginsTest.setup(evalRateLoopMarginsTest.cfg("px4", "motor_params", 0));
            testCase.verifyFalse(eval.rateLoopMargins(p, k.gains).exact, "the lag switches between 12.5 and 25 ms");
        end

        function measuredAtTuned65ms(testCase)
            testCase.verifyMeasured(evalRateLoopMarginsTest.cfg("tuned", "motor_params_lag_65ms", 3), 0.001, 0.1);
        end

        function measuredWithDelayMomentumMassAndMountingError(testCase)
            % Everything that the gain sets leave at zero, and axes that act on each other.
            cfg = evalRateLoopMarginsTest.cfg("px4", "motor_params_lag_35ms", 0);
            cfg.command_delay_s = 0.00325;
            cfg.levels = struct("rotor_body", propulsion.RotorBodyModel.momentum);
            cfg.inertia_factor = 1.2;
            cfg.motor_tilt_error_deg = [2 -1 0 1];
            testCase.verifyMeasured(cfg, 0.001, 0.1);
        end

        function measuredWithTheDefaultMotor(testCase)
            % Lags of 12.5 ms up and 25 ms down: the loop is not linear, the mean of both is close.
            testCase.verifyMeasured(evalRateLoopMarginsTest.cfg("px4", "motor_params", 0), 0.02, 1.5);
        end

        function badInputRaises(testCase)
            [p, k] = evalRateLoopMarginsTest.setup(evalRateLoopMarginsTest.cfg("px4", "motor_params", 0));
            testCase.verifyError(@() eval.rateLoopMargins(struct(), k.gains), "eval:input");
            testCase.verifyError(@() eval.rateLoopMargins(p, struct()), "eval:input");
            testCase.verifyError(@() eval.rateLoopMargins(p, k.gains, [3; 2]), "eval:input");
            testCase.verifyError(@() eval.rateLoopMargins(p, k.gains, 250), "eval:input");
            testCase.verifyError(@() eval.loopMargins([1; 2], [1; NaN], @(f) f), "eval:input");
            heavy = p;
            heavy.mass_properties.mass_kg = 10;
            testCase.verifyError(@() eval.rateLoopMargins(heavy, k.gains), "eval:hover");
            weak = p;
            weak.rotor(2).omega_max_scale = 0.7;   % hover needs 0.77 of the speed range
            testCase.verifyError(@() eval.rateLoopMargins(weak, k.gains), "eval:hover");
        end
    end

    methods
        function verifyMeasured(testCase, cfg, gainTol, phaseTol_deg)
            % Test frequencies in Hz per axis: at, below and above the crossover, no frequency twice.
            tones = {[2 3.2 4.2 8], [2.2 3.4 4.4 8.2], [0.4 1 2.6]};
            [p, k] = evalRateLoopMarginsTest.setup(cfg);
            [f, measured, log] = evalRateLoopMarginsTest.measure(cfg, tones);
            testCase.assertTrue(all(log.torque_setpoint_achieved), "small signals: no motor at a limit");
            for axis = 1:3
                [~, r] = eval.rateLoopMargins(p, k.gains, f{axis});
                ratio = measured{axis} ./ r.loop(:, axis);
                testCase.log(1, sprintf("axis %d: gain %s %%, phase %s deg", axis, mat2str(100 * (abs(ratio') - 1), 2), mat2str(rad2deg(angle(ratio')), 2)));
                testCase.verifyEqual(abs(ratio), ones(size(ratio)), "AbsTol", gainTol, "gain, axis " + axis);
                testCase.verifyEqual(rad2deg(angle(ratio)), zeros(size(ratio)), "AbsTol", phaseTol_deg, "phase, axis " + axis);
            end
        end
    end

    methods (Static)
        function cfg = cfg(gains, motor, tilt_deg)
            % Level hover with exactly the thrust that carries the weight, rate loop alone.
            vehicle = rigid_body_params().rigid_body_params;
            f = x500_corrected().x500_corrected.THR_MDL_FAC;
            speed = sqrt(vehicle.mass_kg * vehicle.gravity_m_s2 / (4 * cosd(tilt_deg)) / vehicle.motor_thrust_coeff_n_s2);
            x = (speed - 150) / 850;
            cfg = struct("duration_s", evalRateLoopMarginsTest.Settle_s + evalRateLoopMarginsTest.Window_s, ...
                "initial_state", [0; 0; -100; 0; 0; 0; 1; 0; 0; 0; 0; 0; 0], "thrust_sp", [0; 0; -(f * x^2 + (1 - f) * x)], ...
                "motor_params", motor, "motor_tilt_deg", tilt_deg);
            if gains == "tuned"
                cfg.gains = tuned_setup_lag_35ms_tilt_3deg().tuned_setup_lag_35ms_tilt_3deg.gains;
            end
        end

        function [p, k] = setup(cfg)
            [p, ~, ~, k] = models.loopSetup(cfg);
        end

        function [f, loop, log] = measure(cfg, tones)
            amplitude = 0.002;   % normalised torque per sine
            rows = models.firstFlightSchedule();
            at = find([rows.block] == "mc_rate_control");
            extra = rows(at);
            extra.block = "excitation";
            extra.inputs = ["torque_sp", "time_inner_loop_s"];
            extra.outputs = ["torque_excited", ""];
            extra.state = "";
            extra.inModel = false;
            sines = strings(1, 3);
            for axis = 1:3
                sines(axis) = sprintf("sum(sin(2 * pi * %s * time_inner_loop_s + (1:%d) .^ 2))", mat2str(tones{axis}), numel(tones{axis}));
            end
            excitation = compose("%g * [%s]", amplitude, join(sines, "; "));
            extra.call = "torque_sp + " + excitation;
            rows = [rows(1:at), extra, rows(at + 1:end)];
            allocator = find([rows.block] == "control_allocator");
            rows(allocator).inputs = ["torque_excited", "thrust_sp"];
            rows(allocator).call = replace(rows(allocator).call, "torque_sp", "torque_excited");
            log = run_loop(cfg, rows);
            tick = (round(evalRateLoopMarginsTest.Settle_s / 0.002):round(cfg.duration_s / 0.002) - 1)';
            t = tick * 0.002;
            c = log.torque_sp(8 * tick + 1, :);
            f = cell(1, 3);
            loop = cell(1, 3);
            for axis = 1:3
                f{axis} = tones{axis}(:);
                d = amplitude * sum(sin(2 * pi * t * tones{axis} + (1:numel(tones{axis})) .^ 2), 2);
                toFourier = exp(-2i * pi * f{axis} * t');
                loop{axis} = -(toFourier * c(:, axis)) ./ (toFourier * (c(:, axis) + d));
            end
        end
    end
end
