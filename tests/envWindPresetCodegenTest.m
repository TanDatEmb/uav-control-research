classdef envWindPresetCodegenTest < matlab.unittest.TestCase
    % Code generation of plant.windStep with a turbulence level and a discrete gust (issue #336): the MEX matches MATLAB within 1e-12.

    properties (TestParameter)
        Hold = struct("finite", 1, "stays", Inf);
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "config/env"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
            [licensed, why] = coder_license("matlab");
            testCase.assumeTrue(licensed, why);
        end
    end

    methods (Test)
        function presetWithGustMatchesMatlab(testCase, Hold)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(fixture.Folder));
            p = env.windPreset(environment_params().environment_params, wind_presets().wind_presets, Beaufort=3, ...
                Turbulence=env.TurbulenceLevel.moderate, Heading_rad=1, GustLength_m=2, GustHold_m=Hold, GustStart_s=0.2);
            if isinf(Hold), p.wind_speed_20ft_m_s = NaN; end   % the strength from the mean wind, with a gust
            dt = 0.002;
            name = "windPresetMex" + isinf(Hold);
            codegen("-config:mex", "plant.windStep", "-args", ...
                {zeros(13, 1), zeros(3, 1), env.drydenStepInit(), coder.Constant(p), 0, coder.Constant(dt)}, "-o", name);
            testCase.addTeardown(@() clear(name));
            eta = env.windWhiteNoise(63, 1000);
            s = env.drydenStepInit();
            sMex = s;
            for k = 1:1000
                x = [0; 0; -10; sin(k / 100); 0; 0; 1; zeros(6, 1)];
                [wind, s] = plant.windStep(x, eta(:, k), s, p, 0, dt);
                [windMex, sMex] = feval(name, x, eta(:, k), sMex, p, 0, dt);
                testCase.verifyEqual(windMex, wind, "AbsTol", 1e-12);
            end
            testCase.verifyEqual(sMex, s, "AbsTol", 1e-12);
            testCase.verifyGreaterThan(s.gust_distance_m, 5, "through the whole gust");
        end
    end
end
