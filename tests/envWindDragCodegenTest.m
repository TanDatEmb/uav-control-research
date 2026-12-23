classdef envWindDragCodegenTest < matlab.unittest.TestCase
    % Code generation of plant.windStep and aero.bodyDrag at both levels (issue #63): each MEX matches MATLAB within 1e-12,
    % plus one hand value. The parameters are compile-time constants, as the levels in the model (ADR-0005 D31).

    properties (TestParameter)
        Level = struct("L0", 0, "L1", 1);
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "config/env", "config/vehicle"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
            testCase.assumeTrue(license("test", "MATLAB_Coder") == 1 && ~isempty(which("codegen")), "MATLAB Coder needed");
        end
    end

    methods (TestMethodSetup)
        function useTemporaryFolder(testCase)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(fixture.Folder));
        end
    end

    methods (Test)
        function windGeneratesAndMatchesMatlab(testCase, Level)
            p = environment_params().environment_params;
            p.level.wind = env.WindModel(Level);
            p.wind_ned_m_s = [4; -3; 0.5];
            dt = 0.002;
            name = sprintf("windStepMex%d", Level);
            codegen("-config:mex", "plant.windStep", "-args", ...
                {zeros(13, 1), zeros(3, 1), env.drydenStepInit(), coder.Constant(p), 0, coder.Constant(dt)}, "-o", name);
            testCase.addTeardown(@() clear(name));
            eta = env.windWhiteNoise(63, 1000);
            s = env.drydenStepInit();
            sMex = s;
            for k = 1:1000
                x = [0; 0; -0.05 * k; 5 * sin(k / 100); 2; -1; 1; zeros(6, 1)];
                [wind, s] = plant.windStep(x, eta(:, k), s, p, 0, dt);
                [windMex, sMex] = feval(name, x, eta(:, k), sMex, p, 0, dt);
                testCase.verifyEqual(windMex, wind, "AbsTol", 1e-12);
            end
            testCase.verifyEqual(sMex, s, "AbsTol", 1e-12);
            if Level == 0
                testCase.verifyEqual(windMex, [4; -3; 0.5]);
            else
                testCase.verifyGreaterThan(norm(windMex - [4; -3; 0.5]), 1e-3);
            end
        end

        function dragGeneratesAndMatchesMatlab(testCase, Level)
            p = body_aero_params().body_aero_params;
            p.level.body_aero = aero.BodyAeroModel(Level);
            air = struct("air_density_kg_m3", 1.225, "air_velocity_frd_m_s", [10; 0; 0], "body_rates_frd_rad_s", zeros(3, 1), ...
                "height_agl_m", 100, "down_axis_frd", [0; 0; 1]);
            name = sprintf("bodyDragMex%d", Level);
            codegen("-config:mex", "aero.bodyDrag", "-args", {air, coder.Constant(p)}, "-o", name);
            testCase.addTeardown(@() clear(name));
            testCase.verifyEqual(feval(name, air, p).force_frd_n, [-1.225 * Level; 0; 0], "AbsTol", 1e-12);
            stream = RandStream("mt19937ar", "Seed", 63);
            for k = 1:200
                air.air_velocity_frd_m_s = 10 * randn(stream, 3, 1);
                testCase.verifyEqual(feval(name, air, p), aero.bodyDrag(air, p), "AbsTol", 1e-12);
            end
        end
    end
end
