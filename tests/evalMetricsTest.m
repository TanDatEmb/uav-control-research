classdef evalMetricsTest < matlab.unittest.TestCase
    % src/+eval metrics on synthetic signals with known answers (issue #57). Step times: tolerance one 0.25 ms sample.

    properties (Constant)
        Dt = 0.00025;   % s, the plant step of the logs
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "config/vehicle"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function secondOrderStep(testCase)
            % y = 1 - e^(-z w t) (cos(wd t) + z w / wd sin(wd t)) with z = 0.5, w = 3 rad/s, starting at 0.5 s, scaled by 7.
            % Known: overshoot 100 e^(-pi z / sqrt(1 - z^2)) = 16.303 %; crossings from fzero on the formula.
            z = 0.5;
            w = 3;
            wd = w * sqrt(1 - z ^ 2);
            f = @(t) 1 - exp(-z * w * t) .* (cos(wd * t) + z * w / wd * sin(wd * t));
            t = (0:evalMetricsTest.Dt:20)';
            y = zeros(size(t));
            y(t >= 0.5) = 7 * f(t(t >= 0.5) - 0.5);
            m = eval.stepMetrics(t, y, 0.5);
            peak = pi / wd;
            rise = fzero(@(x) f(x) - 0.9, [0 peak]) - fzero(@(x) f(x) - 0.1, [0 peak]);
            % extrema at n pi / wd are 1 -+ 0.16303^n: 0.0266 (n = 2) is the last above 2 %, 0.0043 (n = 3) is inside
            settle = fzero(@(x) f(x) - 0.98, [2 * peak, 3 * peak]);
            testCase.verifyEqual(m.steady_state, 7, "AbsTol", 1e-9);
            testCase.verifyEqual(m.overshoot_pct, 100 * exp(-pi * z / sqrt(1 - z ^ 2)), "AbsTol", 1e-5);
            testCase.verifyEqual(m.rise_s, rise, "AbsTol", evalMetricsTest.Dt);
            testCase.verifyEqual(m.settle_s, settle, "AbsTol", evalMetricsTest.Dt);
        end

        function piecewiseStepExactValues(testCase)
            % 1 kHz samples, step at 1 s: ramp 0 to 1 in 1 s (rise 0.8 s), 1.3 for 0.5 s, 1.0 after it, then a mean of 1.01 and
            % 0.99 over the last 2 s (steady state 1, not the last sample). Settled at 2.5 s, 1.5 s after the step.
            t = (0:10000)' / 1000;
            y = min(max(t - 1, 0), 1);
            y(t >= 2 & t < 2.5) = 1.3;
            late = find(t >= 6);   % the last 2 s of the window [1, 8]
            y(late) = 1 + 0.01 * (-1) .^ (1:numel(late))';
            y(late(1)) = 1;        % 2001 samples: the other 2000 average to 1
            y(t > 8) = 5;          % after the window
            m = eval.stepMetrics(t, y, 1, 8);
            testCase.verifyEqual(m.steady_state, 1, "AbsTol", 1e-12);
            testCase.verifyEqual(m.rise_s, 0.8, "AbsTol", 1.001e-3);
            testCase.verifyEqual(m.overshoot_pct, 30, "AbsTol", 1e-10);
            testCase.verifyEqual(m.settle_s, 1.5, "AbsTol", 1e-9);
            testCase.verifyError(@() eval.stepMetrics(t, -y, 1, 8), "eval:input");
            testCase.verifyError(@() eval.stepMetrics(t, y, 1, 2.5), "eval:input");
            testCase.verifyError(@() eval.stepMetrics(t, y, 1, 11), "eval:input");
            testCase.verifyError(@() eval.stepMetrics(t, y, NaN, 8), "eval:input");
            testCase.verifyError(@() eval.stepMetrics([t(1:end - 1); Inf], y, 1, 8), "eval:input");
            testCase.verifyEqual(eval.stepMetrics(t, double(t >= 1), 1).settle_s, 0, "never outside the band");
        end

        function steadyStateWindowIsTheLastTwoSeconds(testCase)
            % 2 until 2 s before the end, 1 from there on: the mean over exactly the last 2 s is 1.
            t = (0:8000)' / 1000;
            y = 2 * (t >= 1);
            y(t >= 6) = 1;
            m = eval.stepMetrics(t, y, 1);
            testCase.verifyEqual(m.steady_state, 1, "AbsTol", 1e-12);
            testCase.verifyEqual(m.overshoot_pct, 100, "AbsTol", 1e-12);
            testCase.verifyEqual(m.settle_s, 5, "AbsTol", 1e-9);
        end

        function neverSettledIsInf(testCase)
            t = (0:8000)' / 1000;
            y = double(t >= 1);
            y(end) = 1.1;
            testCase.verifyEqual(eval.stepMetrics(t, y, 1).settle_s, Inf);
        end

        function hoverErrors(testCase)
            % Largest error inside the window: 3-4-12 mm (13 mm) and 0.01 rad about an oblique axis; larger ones outside it.
            t = (0:100)' / 10;
            state = repmat([1 2 -10 0 0 0 1 0 0 0 0 0 0], 101, 1);
            state(51, 1:3) = [1.003 2.004 -10.012];
            state(61, 7:10) = -[cos(0.005), sin(0.005) * [2 -1 2] / 3];   % the sign of q does not matter
            state(1, 1:3) = [9 9 9];
            state(101, 7:10) = [0 1 0 0];
            m = eval.hoverMetrics(t, state, [1; 2; -10], [1; 0; 0; 0], [1 9]);
            testCase.verifyEqual(m.position_error_max_m, 0.013, "AbsTol", 1e-12);
            testCase.verifyEqual(m.attitude_error_max_rad, 0.01, "AbsTol", 1e-12);
            m = eval.hoverMetrics(t, state, [1; 2; -10], [1; 0; 0; 0], [0 10]);   % both ends included
            testCase.verifyEqual(m.position_error_max_m, norm([8 7 19]), "AbsTol", 1e-12);
            testCase.verifyEqual(m.attitude_error_max_rad, pi, "AbsTol", 1e-12);
            testCase.verifyError(@() eval.hoverMetrics(t, state, [1; 2; -10], [1; 0; 0; 0], [1 11]), "eval:input");
            testCase.verifyError(@() eval.hoverMetrics(t, state, [1; 2; -10], [1; 0; 0; 0], [1 NaN]), "eval:input");
            testCase.verifyError(@() eval.hoverMetrics(t, state, [1; 2; -10], zeros(4, 1), [1 9]), "eval:input");
            testCase.verifyError(@() eval.hoverMetrics(t, state, [1; 2; -10], [1; 0; 0; 0], [1.01 1.09]), "eval:input");
        end

        function touchdownAtTheFirstContactStep(testCase)
            % Level descent at 0.7 m/s from 0.5 m above the contact height, flight from 1 s: the feet touch 0.5 / 0.7 s later,
            % at the first 0.25 ms step with a foot below the ground, 6 steps into a 2 ms tick; landed 3 s after it.
            contact = ground_contact_params().ground_contact_params;
            height = contact.contact_pos_frd_m(3, 1);
            t = (0:evalMetricsTest.Dt:6)';
            z = min(-height - 0.5 + 0.7 * max(t - 1, 0), -height + 5e-4);
            z(t < 0.5) = -height + 5e-4;   % on the ground before the flight
            state = [zeros(numel(t), 2), z, zeros(numel(t), 2), 0.7 + 0.01 * t, repmat([1 0 0 0 0 0 0], numel(t), 1)];
            k = ceil(0.5 / 0.7 / evalMetricsTest.Dt) + round(1 / evalMetricsTest.Dt) + 1;
            tick = (0:0.02:6)';
            landed = tick < 0.5 | tick >= t(k) + 3;
            m = eval.touchdownMetrics(t, state, contact, 1, tick, landed);
            testCase.verifyEqual(m.contact_s, t(k), "AbsTol", 1e-12);
            testCase.verifyNotEqual(mod(k - 1, 8), 0, "a 2 ms flag would miss this step");
            testCase.verifyEqual(m.contact_vz_m_s, 0.7 + 0.01 * t(k), "AbsTol", 1e-12);
            testCase.verifyEqual(m.landed_after_s, tick(find(tick >= t(k) + 3, 1)) - t(k), "AbsTol", 1e-12);
            testCase.verifyEqual(eval.touchdownMetrics(t, state, contact, 1, tick, tick < 0.5).landed_after_s, Inf);
            testCase.verifyError(@() eval.touchdownMetrics(t, state, contact, 0.2, tick, landed), "eval:input");
            testCase.verifyError(@() eval.touchdownMetrics(t(1:5000), state(1:5000, :), contact, 1, tick, landed), "eval:noContact");
            testCase.verifyError(@() eval.touchdownMetrics(t, state, contact, -1, tick, landed), "eval:input");
            state(5000, 1) = NaN;
            testCase.verifyError(@() eval.touchdownMetrics(t, state, contact, 1, tick, landed), "eval:input", "not a contact");
        end

        function saturationShareAndHoldRange(testCase)
            % 200 samples, 100 in flight, 7 of them with a motor at 0 or 1 (one with two motors): 7 %.
            command = 0.5 * ones(200, 4);
            command(51:53, 1) = 0;
            command(60:63, 4) = 1;
            command(60, 2) = 0;
            command(70, 3) = 0.03;   % outside 0.05..0.95, not saturated
            command(71, 3) = 0.97;
            command(1:20, :) = 0;    % saturated on the ground
            command(101:110, 2) = 0.2;
            command(101:110, 3) = 0.8;
            index = (1:200)';
            m = eval.saturationMetrics(command, index >= 51 & index <= 150, index >= 91 & index <= 120);
            testCase.verifyEqual(m.saturated_pct, 7, "AbsTol", 1e-12);
            testCase.verifyEqual([m.hold_min m.hold_max], [0.2 0.8], "AbsTol", 1e-12);
            testCase.verifyError(@() eval.saturationMetrics(command, index > 200, index > 100), "eval:input");
        end
    end
end
