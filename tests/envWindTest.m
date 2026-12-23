classdef envWindTest < matlab.unittest.TestCase
    % Dryden wind (issue #63, docs/PLANT_ARCHITECTURE.md 11.1 and 11.4): env.drydenParameters, env.drydenStep,
    % env.windWhiteNoise and plant.windStep. Not wired into the model yet.
    % The spectra are checked without random numbers: the matrices of the linear filter are read from single steps, then the
    % stationary variance comes from the Lyapunov equation and the spectrum from the discrete transfer function.

    properties (Constant)
        Dt = 0.002;
    end

    properties (TestParameter)
        Airspeed = struct("V1", 1, "V5", 5, "V15", 15);
        Height = struct("low", 3.048, "mid", 50);
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "config/env"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Test)
        function scalesAndIntensitiesMatchHandValues(testCase)
            % In feet: h = 10, 100, 1000 gives c = 0.18523, 0.2593, 1.0. L_u = h / c^1.2 (ft), sigma_u = sigma_w / c^0.4.
            % At 1000 ft the turbulence is isotropic: L_u = L_w = 1000 ft, sigma_u = sigma_w.
            feet = [10, 100, 1000];
            c = [0.18523, 0.2593, 1];
            for k = 1:3
                [L, sigma] = env.drydenParameters(feet(k) * 0.3048, 8);
                Lu = 0.3048 * feet(k) / c(k)^1.2;
                testCase.verifyEqual(L, [Lu; Lu; 0.3048 * feet(k)], "RelTol", 1e-12);
                testCase.verifyEqual(sigma, [0.8 / c(k)^0.4; 0.8 / c(k)^0.4; 0.8], "RelTol", 1e-12);
            end
            [L, sigma] = env.drydenParameters(3.048, 1);
            testCase.verifyEqual([L(1), sigma(1) / sigma(3)], [23.05, 1.963], "AbsTol", 5e-3);   % numbers of 11.1
        end

        function heightIsLimitedWithoutAStep(testCase)
            for limit = [3.048, 304.8]
                outside = limit + sign(limit - 100) * [1e-9, 1, 1e4];   % below the lower and above the upper limit
                [L0, sigma0] = env.drydenParameters(limit, 8);
                for h = outside
                    [L, sigma] = env.drydenParameters(h, 8);
                    testCase.verifyEqual([L; sigma], [L0; sigma0]);
                end
                [L, sigma] = env.drydenParameters(limit - sign(limit - 100) * 1e-9, 8);
                testCase.verifyEqual([L; sigma], [L0; sigma0], "RelTol", 1e-8);
            end
        end

        function varianceMatchesTheFormula(testCase, Airspeed, Height)
            [filters, sigma] = testCase.identify(Airspeed, Height);
            for axis = 1:3
                f = filters(axis);
                n = size(f.A, 1);
                P = reshape((eye(n^2) - kron(f.A, f.A)) \ reshape(f.B * f.B', [], 1), n, n);
                testCase.verifyEqual(f.C * P * f.C', sigma(axis)^2, "RelTol", 1e-4, sprintf("axis %d", axis));
            end
        end

        function spectrumMatchesTheFormula(testCase, Airspeed, Height)
            % One-sided, rad/s: the discrete spectrum of unit white noise is dt / pi.
            [filters, sigma, L] = testCase.identify(Airspeed, Height);
            for axis = 1:3
                f = filters(axis);
                T = L(axis) / Airspeed;
                for a = [0.3, 1, 3]   % w L / V
                    if axis == 1
                        expected = sigma(1)^2 * 2 * T / pi / (1 + a^2);
                    else
                        expected = sigma(axis)^2 * T / pi * (1 + 3 * a^2) / (1 + a^2)^2;
                    end
                    z = exp(1i * a / T * testCase.Dt);
                    H = f.C * ((z * eye(size(f.A)) - f.A) \ f.B);
                    testCase.verifyEqual(abs(H)^2 * testCase.Dt / pi, expected, "RelTol", 1e-4, ...
                        sprintf("axis %d, w L / V = %g", axis, a));
                end
            end
        end

        function theFilterIsLinearAndUsesTheOldStates(testCase)
            % The output does not depend on this step's noise, and the states start at zero: the first wind is the mean wind.
            p = envWindTest.dryden([3; 4; 0.5]);
            s = env.drydenStepInit();
            first = env.drydenStep(10, 5, [1; -2; 3], s, p, testCase.Dt);
            testCase.verifyEqual(first, p.wind_ned_m_s);
            [~, once] = env.drydenStep(10, 5, [1; -2; 3], s, p, testCase.Dt);
            [~, twice] = env.drydenStep(10, 5, 2 * [1; -2; 3], s, p, testCase.Dt);
            for name = ["longitudinal", "lateral", "vertical"]
                testCase.verifyEqual(twice.(name), 2 * once.(name), "RelTol", 1e-14);
            end
        end

        function zeroWindEqualsTheSteadyLevel(testCase)
            eta = env.windWhiteNoise(3, 500);
            steady = envWindTest.dryden(zeros(3, 1));
            steady.level.wind = env.WindModel.steady;
            [windDryden, ~] = testCase.hoverWind(envWindTest.dryden(zeros(3, 1)), eta);
            [windSteady, s] = testCase.hoverWind(steady, eta);
            testCase.verifyEqual(windDryden, windSteady);
            testCase.verifyEqual(windSteady, zeros(3, 500));
            testCase.verifyEqual(s, env.drydenStepInit(), "L0 holds the states");
            vertical = testCase.hoverWind(envWindTest.dryden([0; 0; 2]), eta);
            testCase.verifyEqual(vertical, repmat([0; 0; 2], 1, 500), "a vertical mean wind gives no turbulence");
        end

        function steadyWindPassesUnchanged(testCase)
            p = envWindTest.dryden([3.1; -4.2; 0.7]);
            p.level.wind = env.WindModel.steady;
            testCase.verifyEqual(plant.windStep(zeros(13, 1), nan(3, 1), env.drydenStepInit(), p, 0, testCase.Dt), [3.1; -4.2; 0.7]);
        end

        function axesFollowTheMeanWind(testCase)
            % Same speed, height and noise: only the heading of the gust differs. u_g along the wind, v_g to its right, w_g down.
            headings = [0, 90, 45, 180];   % deg from north, clockwise
            along = [1 0 1/sqrt(2) -1; 0 1 1/sqrt(2) 0; 0 0 0 0];
            right = [0 -1 -1/sqrt(2) 0; 1 0 1/sqrt(2) -1; 0 0 0 0];
            s = struct("longitudinal", 0.7, "lateral", [0.4; -0.9], "vertical", [-1.1; 0.3]);
            [~, sigma] = env.drydenParameters(10, 6);
            shape = [sqrt(3), 1 - sqrt(3)];
            for k = 1:numel(headings)
                wind = env.drydenStep(10, 6, zeros(3, 1), s, envWindTest.dryden(6 * along(:, k)), testCase.Dt);
                expected = 6 * along(:, k) + sigma(1) * 0.7 * along(:, k) + sigma(2) * (shape * s.lateral) * right(:, k) ...
                    + sigma(3) * (shape * s.vertical) * [0; 0; 1];
                testCase.verifyEqual(wind, expected, "AbsTol", 1e-12, sprintf("%d deg", headings(k)));
            end
        end

        function sameSeedGivesTheSameWind(testCase)
            before = rng;
            first = env.windWhiteNoise(42, 1000);
            testCase.verifyEqual(rng, before, "the global random stream does not change");
            testCase.verifySize(first, [3 1000]);
            testCase.verifyEqual(env.windWhiteNoise(42, 1000), first);
            testCase.verifyEqual(env.windWhiteNoise(42, 400), first(:, 1:400), "a shorter flight sees the same wind");
            testCase.verifyNotEqual(env.windWhiteNoise(43, 1000), first);
            p = envWindTest.dryden([5; 0; 0]);
            wind = testCase.hoverWind(p, first);
            testCase.verifyEqual(testCase.hoverWind(p, first), wind);
            testCase.verifyNotEqual(testCase.hoverWind(p, env.windWhiteNoise(43, 1000)), wind);
        end

        function truthWrapperPassesHeightAndAirspeed(testCase)
            % Ground at z = 1 (NED), vehicle at z = -9: 10 m above the ground. v - W = [3; -4; 12]: airspeed 13 m/s.
            p = envWindTest.dryden([4; 3; 1]);
            s = struct("longitudinal", 1, "lateral", [1; 2], "vertical", [3; 4]);
            x = [100; 50; -9; 7; -1; 13; 1; 0; 0; 0; 0.1; 0.2; 0.3];
            [wind, next] = plant.windStep(x, [1; 2; 3], s, p, 1, testCase.Dt);
            [windEnv, nextEnv] = env.drydenStep(10, 13, [1; 2; 3], s, p, testCase.Dt);
            testCase.verifyEqual(wind, windEnv);
            testCase.verifyEqual(next, nextEnv);
            [~, sigma] = env.drydenParameters(10, 5);   % W_20 is the horizontal speed only
            testCase.verifyEqual(norm(wind - [4; 3; 1]), norm(sigma .* [1; sqrt(3) + 2 - 2 * sqrt(3); 3 * sqrt(3) + 4 - 4 * sqrt(3)]), ...
                "RelTol", 1e-12);
        end

        function airspeedHasALowerLimit(testCase)
            p = envWindTest.dryden([4; 3; 0]);
            s = struct("longitudinal", 1, "lateral", [1; 2], "vertical", [3; 4]);
            [~, still] = env.drydenStep(10, 0, [1; 2; 3], s, p, testCase.Dt);
            [~, slow] = env.drydenStep(10, 0.1, [1; 2; 3], s, p, testCase.Dt);
            [~, faster] = env.drydenStep(10, 0.2, [1; 2; 3], s, p, testCase.Dt);
            testCase.verifyEqual(still, slow);
            testCase.verifyNotEqual(faster, slow);
        end

        function badInputIsRejected(testCase)
            p = envWindTest.dryden([5; 0; 0]);
            s = env.drydenStepInit();
            x = zeros(13, 1);
            eta = zeros(3, 1);
            dt = testCase.Dt;
            for bad = {zeros(12, 1), nan(13, 1), single(x), complex(x)}
                testCase.verifyError(@() plant.windStep(bad{1}, eta, s, p, 0, dt), "plant:size");
            end
            for bad = {zeros(1, 3), nan(3, 1), [0; Inf; 0]}
                testCase.verifyError(@() plant.windStep(x, bad{1}, s, p, 0, dt), "plant:size");
            end
            testCase.verifyError(@() plant.windStep(x, eta, s, p, NaN, dt), "plant:params");
            testCase.verifyError(@() plant.windStep(x, eta, s, p, single(0), dt), "plant:params");
            for bad = {0, -1, NaN, Inf, single(0.002), 0.002 + 1i}
                testCase.verifyError(@() plant.windStep(x, eta, s, p, 0, bad{1}), "plant:params");
            end
            for bad = {[1 0 0], [NaN; 0; 0], single([1; 0; 0]), [1i; 0; 0]}
                q = p;
                q.wind_ned_m_s = bad{1};
                testCase.verifyError(@() plant.windStep(x, eta, s, q, 0, dt), "plant:params");
            end
            q = p;
            q.level.wind = 1;   % a number is not a level
            testCase.verifyError(@() plant.windStep(x, eta, s, q, 0, dt), "plant:params");
            for bad = {-1, 1.5, 2^32, NaN, [1 2], single(1)}
                testCase.verifyError(@() env.windWhiteNoise(bad{1}, 10), "env:input");
            end
            for bad = {0, 1.5, Inf, NaN, [1 2]}
                testCase.verifyError(@() env.windWhiteNoise(1, bad{1}), "env:input");
            end
        end
    end

    methods
        function [filters, sigma, L] = identify(testCase, airspeed, height)
            %IDENTIFY A, B, C of the filter of each axis from single steps. The wind blows north, so u, v, w are N, E, D.
            p = envWindTest.dryden([10; 0; 0]);
            [L, sigma] = env.drydenParameters(height, 10);
            names = ["longitudinal", "lateral", "vertical"];
            order = [1, 2, 2];
            filters = struct("A", cell(1, 3), "B", [], "C", []);
            for axis = 1:3
                n = order(axis);
                for k = 1:n
                    s = env.drydenStepInit();
                    s.(names(axis))(k) = 1;
                    [wind, next] = env.drydenStep(height, airspeed, zeros(3, 1), s, p, testCase.Dt);
                    filters(axis).A(:, k) = next.(names(axis));
                    filters(axis).C(1, k) = wind(axis) - p.wind_ned_m_s(axis);
                end
                eta = zeros(3, 1);
                eta(axis) = 1;
                [~, next] = env.drydenStep(height, airspeed, eta, env.drydenStepInit(), p, testCase.Dt);
                filters(axis).B = next.(names(axis));
            end
        end

        function [wind, s] = hoverWind(testCase, p, eta)
            %HOVERWIND Wind history at hover, 10 m above the ground.
            s = env.drydenStepInit();
            wind = zeros(size(eta));
            for k = 1:size(eta, 2)
                [wind(:, k), s] = plant.windStep([0; 0; -10; zeros(10, 1)], eta(:, k), s, p, 0, testCase.Dt);
            end
        end
    end

    methods (Static)
        function p = dryden(wind_ned_m_s)
            p = environment_params().environment_params;
            p.level.wind = env.WindModel.dryden;
            p.wind_ned_m_s = wind_ned_m_s;
        end
    end
end
