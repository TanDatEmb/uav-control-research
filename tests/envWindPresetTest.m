classdef envWindPresetTest < matlab.unittest.TestCase
    % Beaufort presets, turbulence levels and the discrete gust (issue #336, docs/PLANT_ARCHITECTURE.md 11.1): config/env/wind_presets.m,
    % env.windPreset, env.gustMagnitude, env.discreteGustStep and their use in env.drydenStep and plant.windStep.

    properties (Constant)
        Dt = 0.002;
    end

    properties (TestParameter)
        Turbulence = struct("light", {{1, 15, 0.77}}, "moderate", {{2, 30, 1.54}}, "severe", {{3, 45, 2.31}});   % member, kt, sigma_w
        Beaufort = struct("calm", 0, "strong", 6);
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "config/env"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Static)
        function p = base()
            p = environment_params().environment_params;
        end

        function p = preset(varargin)
            p = env.windPreset(envWindPresetTest.base(), wind_presets().wind_presets, varargin{:});
        end

        function p = gust(size_ned, length, hold, start)
            % Mean wind 5 m/s north, no turbulence, a gust.
            p = envWindPresetTest.base();
            p.level.wind = env.WindModel.dryden;
            p.wind_ned_m_s = [5; 0; 0];
            p.wind_speed_20ft_m_s = 0;
            p.gust_ned_m_s = size_ned;
            p.gust_length_m = length;
            p.gust_hold_m = hold;
            p.gust_start_s = start;
        end
    end

    methods
        function wind = fly(testCase, p, eta, velocity)
            % Wind history of a vehicle 10 m above the ground with a constant velocity.
            s = env.drydenStepInit();
            wind = zeros(size(eta));
            for k = 1:size(eta, 2)
                [wind(:, k), s] = plant.windStep([0; 0; -10; velocity; 1; zeros(6, 1)], eta(:, k), s, p, 0, testCase.Dt);
            end
        end
    end

    methods (Test)
        function beaufortTable(testCase)
            % MeteoSwiss, November 2023 (WMO Manual on Codes I.1, p. 463). The middle of each range is the mean wind.
            t = wind_presets().wind_presets.beaufort;
            testCase.verifyEqual([t.force; t.lowest_m_s; t.highest_m_s]', ...
                [0 0 0.2; 1 0.3 1.5; 2 1.6 3.3; 3 3.4 5.4; 4 5.5 7.9; 5 8 10.7; 6 10.8 13.8; 7 13.9 17.1]);
            testCase.verifyEqual(t.mean_speed_m_s, (t.lowest_m_s + t.highest_m_s) / 2, "AbsTol", 1e-12);
            for k = 1:8
                testCase.verifyEqual(testCase.preset("Beaufort", k - 1).wind_ned_m_s, [t.mean_speed_m_s(k); 0; 0], "AbsTol", 1e-12);
            end
        end

        function headingTurnsTheMeanWind(testCase)
            p = testCase.preset("Beaufort", 3, "Heading_rad", pi / 2);
            testCase.verifyEqual(p.wind_ned_m_s, [0; 4.4; 0], "AbsTol", 1e-12, "to the east");
            p = testCase.preset("Beaufort", 3, "Heading_rad", -3 * pi / 4);
            testCase.verifyEqual(p.wind_ned_m_s, 4.4 * [-1; -1; 0] / sqrt(2), "AbsTol", 1e-12, "to the south-west");
        end

        function turbulenceDoesNotDependOnTheMeanWind(testCase, Turbulence, Beaufort)
            % sigma_w = 0.1 W_20 at the output of the block: settled states with a known output give sigma.
            [member, knots, sigmaW] = Turbulence{:};
            p = testCase.preset("Beaufort", Beaufort, "Turbulence", env.TurbulenceLevel(member));
            testCase.verifyEqual(p.level.wind, env.WindModel.dryden);
            testCase.verifyEqual(p.wind_speed_20ft_m_s, knots * 1852 / 3600, "RelTol", 1e-14);
            s = env.drydenStepInit();
            s.longitudinal = 1;
            s.vertical = [1 / sqrt(3); 0];
            wind = plant.windStep([0; 0; -10; zeros(3, 1); 1; zeros(6, 1)], zeros(3, 1), s, p, 0, testCase.Dt) - p.wind_ned_m_s;
            c = 0.177 + 0.000823 * 10 / 0.3048;
            testCase.verifyEqual(wind(3), sigmaW, "AbsTol", 0.006);
            testCase.verifyEqual(wind, 0.1 * knots * 1852 / 3600 * [c^-0.4; 0; 1], "AbsTol", 1e-12);
        end

        function measuredTurbulenceMatchesTheLevel(testCase, Turbulence)
            % 1000 s of hover in 9.35 m/s of wind: the root mean square of the vertical gusts within 10 %, about 470 lengths L_w / V.
            [member, ~, sigmaW] = Turbulence{:};
            p = testCase.preset("Beaufort", 5, "Turbulence", env.TurbulenceLevel(member));
            eta = env.windWhiteNoise(1, 1e5);
            s = env.drydenStepInit();
            down = zeros(1, 1e5);
            for k = 1:1e5
                [wind, s] = env.drydenStep(10, 9.35, eta(:, k), s, p, 0.01);
                down(k) = wind(3);
            end
            testCase.verifyEqual(rms(down), sigmaW, "RelTol", 0.1);
        end

        function nanGivesTheOldTurbulence(testCase)
            % NaN takes W_20 from the horizontal mean wind: bit for bit the wind of a W_20 typed in with that size.
            eta = env.windWhiteNoise(3, 500);
            p = testCase.base();
            testCase.verifyEqual(p.wind_speed_20ft_m_s, NaN, "default");
            testCase.verifyEqual(p.gust_ned_m_s, zeros(3, 1), "default");
            p.level.wind = env.WindModel.dryden;
            p.wind_ned_m_s = [3; -4; 1];
            old = testCase.fly(p, eta, zeros(3, 1));
            p.wind_speed_20ft_m_s = 5;
            testCase.verifyEqual(testCase.fly(p, eta, zeros(3, 1)), old);
            p.wind_speed_20ft_m_s = 10;
            twice = testCase.fly(p, eta, zeros(3, 1));
            testCase.verifyEqual(twice - p.wind_ned_m_s, 2 * (old - p.wind_ned_m_s), "AbsTol", 1e-12);
            p.wind_speed_20ft_m_s = 0;
            testCase.verifyEqual(testCase.fly(p, eta, zeros(3, 1)), repmat(p.wind_ned_m_s, 1, 500), "no turbulence");
        end

        function gustFollowsTheStandard(testCase)
            % Hover in 5 m/s: 0.01 m per step. d_m = 2 m, held for 1 m, from t = 0.1 s (step 50): x = 0.01 (n - 50).
            size_ned = [2; -1; 0.5];
            wind = testCase.fly(testCase.gust(size_ned, 2, 1, 0.1), zeros(3, 700), zeros(3, 1));
            at = @(x) wind(:, 51 + round(x / 0.01)) - [5; 0; 0];
            testCase.verifyEqual(wind(:, 1:51), repmat([5; 0; 0], 1, 51), "nothing before the start");
            testCase.verifyGreaterThan(norm(wind(:, 52) - [5; 0; 0]), 0);
            for x = [0.5 1 1.5]
                testCase.verifyEqual(at(x), size_ned * (1 - cos(pi * x / 2)) / 2, "AbsTol", 1e-10);
                testCase.verifyEqual(at(3 + x), size_ned * (1 + cos(pi * x / 2)) / 2, "AbsTol", 1e-10);
            end
            testCase.verifyEqual([at(2), at(2.5), at(3)], repmat(size_ned, 1, 3), "AbsTol", 1e-10);
            testCase.verifyEqual(at(6), zeros(3, 1), "AbsTol", 1e-10);
            single = testCase.fly(testCase.gust(size_ned, 2, Inf, 0.1), zeros(3, 700), zeros(3, 1));
            testCase.verifyEqual(single(:, end), [5; 0; 0] + size_ned, "AbsTol", 1e-10, "the single gust stays");
            spike = testCase.fly(testCase.gust(size_ned, 2, 0, 0), zeros(3, 500), zeros(3, 1)) - [5; 0; 0];
            testCase.verifyEqual(spike(:, [101 201 301 401]), size_ned * [0.5 1 0.5 0], "AbsTol", 1e-10, "no hold: up and down");
        end

        function calmAirStillPassesTheVehicle(testCase)
            % No mean wind at hover: the gust of 0.01 m passes at 0.1 m/s, 2e-4 m per step, half of it after 25 steps.
            p = testCase.gust([0; 0; 3], 0.01, Inf, 0);
            p.wind_ned_m_s = zeros(3, 1);
            wind = testCase.fly(p, zeros(3, 60), zeros(3, 1));
            testCase.verifyEqual(wind(3, [1 26 51 60]), [0 1.5 3 3], "AbsTol", 1e-10);
        end

        function sameSeedGivesTheSameWind(testCase)
            p = testCase.preset("Beaufort", 5, "Turbulence", env.TurbulenceLevel.severe, "GustLength_m", 3);
            first = testCase.fly(p, env.windWhiteNoise(1, 300), zeros(3, 1));
            testCase.verifyEqual(testCase.fly(p, env.windWhiteNoise(1, 300), zeros(3, 1)), first);
            testCase.verifyNotEqual(testCase.fly(p, env.windWhiteNoise(2, 300), zeros(3, 1)), first);
        end

        function gustFollowsTheAirspeed(testCase)
            % Flying at 5 m/s against the wind the airspeed is 10 m/s: the gust comes twice as fast.
            p = testCase.gust([2; 0; 0], 2, Inf, 0);
            hover = testCase.fly(p, zeros(3, 201), zeros(3, 1));
            fast = testCase.fly(p, zeros(3, 101), [-5; 0; 0]);
            testCase.verifyEqual(fast, hover(:, 1:2:201), "AbsTol", 1e-10);
        end

        function gustAddsToTheTurbulence(testCase)
            eta = env.windWhiteNoise(5, 300);
            p = testCase.gust([2; 0; 1], 2, Inf, 0);
            gust = testCase.fly(p, 0 * eta, zeros(3, 1)) - p.wind_ned_m_s;
            p.wind_speed_20ft_m_s = 8;
            both = testCase.fly(p, eta, zeros(3, 1));
            p.gust_ned_m_s = zeros(3, 1);
            testCase.verifyEqual(both, testCase.fly(p, eta, zeros(3, 1)) + gust, "AbsTol", 1e-12);
        end

        function steadyLevelIgnoresTheGust(testCase)
            p = testCase.gust([2; 0; 1], 2, Inf, 0);
            p.level.wind = env.WindModel.steady;
            testCase.verifyEqual(testCase.fly(p, zeros(3, 300), zeros(3, 1)), repmat([5; 0; 0], 1, 300));
        end

        function gustSizeMatchesFigure8(testCase)
            % V_m / sigma read by eye from figure 8 of MIL-F-8785C at d_m / L = 0.01, 0.1, 1 and 10: 0.4, 1.05, 2.4, 2.6 (within 0.1).
            % At 304.8 m the three lengths are 304.8 m and sigma = 0.1 W_20.
            ratio = [0.01, 0.1, 1, 10];
            read = [0.4, 1.05, 2.4, 2.6];
            for k = 1:4
                size_m_s = env.gustMagnitude(304.8 * ratio(k), 304.8, 10);
                testCase.verifyEqual(size_m_s, read(k) * ones(3, 1), "AbsTol", 0.1, sprintf("d_m / L = %g", ratio(k)));
            end
            % Light level at 10 m, d_m = 5 m: c = 0.20400, L_u = 67.36 m, L_w = 10 m; sigma_u = 1.4574, sigma_w = 0.77167 m/s.
            size_m_s = env.gustMagnitude(5, 10, 15 * 1852 / 3600);
            testCase.verifyEqual(size_m_s, 2.575829 * [1.4574 * sqrt(1 - exp(-10 / 67.36)); 1.4574 * sqrt(1 - exp(-10 / 67.36)); ...
                0.771667 * sqrt(1 - exp(-1))], "RelTol", 1e-3);
        end

        function presetGustPointsAlongTheWind(testCase)
            p = testCase.preset("Beaufort", 4, "Turbulence", env.TurbulenceLevel.moderate, "Heading_rad", pi / 2, ...
                "GustLength_m", 5, "GustHold_m", 20, "GustStart_s", 3, "Height_agl_m", 30);
            magnitude = env.gustMagnitude(5, 30, 30 * 1852 / 3600);
            testCase.verifyEqual(p.gust_ned_m_s, [0; magnitude(1); 0], "AbsTol", 1e-12);
            testCase.verifyEqual([p.gust_length_m, p.gust_hold_m, p.gust_start_s], [5 20 3]);
            p = testCase.preset("Beaufort", 4);
            testCase.verifyEqual(p.level.wind, env.WindModel.steady);
            testCase.verifyEqual(p.gust_ned_m_s, zeros(3, 1));
        end

        function badInputIsRejected(testCase)
            for bad = {8, -1, 2.5, NaN}
                testCase.verifyError(@() testCase.preset("Beaufort", bad{1}), "env:input");
            end
            testCase.verifyError(@() testCase.preset("GustLength_m", 5), "env:input", "a gust needs a turbulence level");
            testCase.verifyError(@() testCase.preset("GustStart_s", 5), "env:input", "no gust to start");
            testCase.verifyError(@() testCase.preset("Height_agl_m", -10), "MATLAB:validators:mustBeNonnegative");
            for bad = {{0, 10, 5}, {-1, 10, 5}, {5, NaN, 5}, {5, -10, 5}, {5, 10, -1}, {5, 10, [1 2]}, {single(5), 10, 5}}
                testCase.verifyError(@() env.gustMagnitude(bad{1}{:}), "env:input");
            end
            good = testCase.gust([2; 0; 0], 2, Inf, 0);
            step = @(p) plant.windStep(zeros(13, 1), zeros(3, 1), env.drydenStepInit(), p, 0, testCase.Dt);
            for bad = {"wind_speed_20ft_m_s", -1; "wind_speed_20ft_m_s", Inf; "wind_speed_20ft_m_s", single(NaN); ...
                    "wind_speed_20ft_m_s", complex(NaN, 1); "gust_hold_m", single(Inf); "gust_start_s", single(1); ...
                    "gust_ned_m_s", [1 0 0]; "gust_ned_m_s", [NaN; 0; 0]; "gust_length_m", 0; "gust_length_m", Inf; ...
                    "gust_hold_m", -1; "gust_hold_m", NaN; "gust_start_s", -1; "gust_start_s", Inf}'
                p = good;
                p.(bad{1}) = bad{2};
                testCase.verifyError(@() step(p), "plant:params", string(bad{1}));
                testCase.verifyError(@() models.checkEnvironment(p, testCase.base(), "a:b"), "a:b", string(bad{1}));
            end
            testCase.verifyEqual(models.checkEnvironment(good, testCase.base(), "a:b"), good);
        end
    end
end
