classdef modelWindPresetTest < matlab.unittest.TestCase
    % models/uav_first_flight.slx flies in a standard wind with turbulence and a discrete gust (issue #336), against
    % tools/run_loop.m with the limits of modelVariantTest/drydenWindMatchesRunLoop. Needs the project open.

    methods (TestClassSetup)
        function setUp(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tools", "tests", "config", "config/vehicle", "config/alloc", "config/ctrl", "config/estimator", ...
                    "config/profiles", "config/env", "config/power"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
            testCase.addTeardown(@() modelEquivalenceTest.close());
            modelEquivalenceTest.close();
        end
    end

    methods (Test)
        function presetWithGustMatchesRunLoop(testCase)
            % 4.4 m/s from the west, turbulence level moderate, a gust over 1 m that starts at 0.2 s, 1 s in the air.
            cfg = modelVariantTest.moving();
            cfg.levels = variant_sets().x500_L1;
            nominal = environment_params().environment_params;
            presets = wind_presets().wind_presets;
            level = {"Beaufort", 3, "Heading_rad", pi / 2, "Turbulence", env.TurbulenceLevel.moderate};
            cfg.environment = env.windPreset(nominal, presets, level{:}, "GustLength_m", 1, "GustStart_s", 0.2);
            [a, ev] = run_loop(cfg);
            b = run_flight(cfg);
            modelEquivalenceTest.verifySplit(testCase, "wind preset 1 s", a, ev, b, false, [3e-7, 3e-7]);
            % The gust and the turbulence level each move the vehicle.
            noGust = cfg;
            noGust.environment = env.windPreset(nominal, presets, level{:});
            light = cfg;
            light.environment.wind_speed_20ft_m_s = presets.turbulence.light_m_s;
            for changed = {run_loop(noGust), run_loop(light)}
                testCase.verifyGreaterThan(max(abs(a.state(end, 1:3) - changed{1}.state(end, 1:3))), 1e-4);
            end
        end
    end
end
