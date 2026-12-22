classdef envAtmosphereCodegenTest < matlab.unittest.TestCase
    % Code generation of env.airDensity at both atmosphere levels (issue #119). The parameters are a compile-time
    % constant, as the levels in the model (non-tunable, ADR-0005 D31). The MEX matches MATLAB within 1e-12 and one
    % reference value per case, so a wrong constant fails here too.

    properties (TestParameter)
        % level, temperature offset (K), density at 1000 m: the constant, the ISO 2533 table, the hydrostatic integral
        Case = struct("isaSeaLevel", [0 0 1.225], "isaAltitude", [1 0 1.11164], "isaAltitudeOffset", [1 20 1.0461357]);
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "config/env"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
            testCase.assumeTrue(license("test", "MATLAB_Coder") == 1 && ~isempty(which("codegen")), "MATLAB Coder needed");
        end
    end

    methods (Test)
        function airDensityGeneratesAndMatchesMatlab(testCase, Case)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(fixture.Folder));
            p = environment_params().environment_params;
            p.level.atmosphere = env.AtmosphereModel(Case(1));
            p.temperature_offset_k = Case(2);
            mexName = sprintf("airDensityMex%d_%d", Case(1), Case(2));
            codegen("-config:mex", "env.airDensity", "-args", {0, coder.Constant(p)}, "-o", mexName);
            testCase.addTeardown(@() clear(mexName));
            for altitude = -2000:250:11000
                testCase.verifyEqual(feval(mexName, altitude, p), env.airDensity(altitude, p), "AbsTol", 1e-12);
            end
            testCase.verifyEqual(feval(mexName, 1000, p), Case(3), "RelTol", 5e-6);
        end
    end
end
