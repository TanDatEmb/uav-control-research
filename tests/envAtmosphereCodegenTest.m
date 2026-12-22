classdef envAtmosphereCodegenTest < matlab.unittest.TestCase
    % Code generation of env.airDensity at both atmosphere levels (issue #119). The parameters are a compile-time
    % constant, as the levels in the model (non-tunable, ADR-0005 D31). The MEX matches MATLAB within 1e-12 and one
    % ISA table value, so a wrong constant fails here too.

    properties (TestParameter)
        Level = struct("isaSeaLevel", 0, "isaAltitude", 1);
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
        function airDensityGeneratesAndMatchesMatlab(testCase, Level)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(fixture.Folder));
            p = environment_params().environment_params;
            p.level.atmosphere = env.AtmosphereModel(Level);
            mexName = "airDensityMex" + Level;
            codegen("-config:mex", "env.airDensity", "-args", {0, coder.Constant(p)}, "-o", mexName);
            testCase.addTeardown(@() clear(mexName));
            for altitude = -2000:250:11000
                testCase.verifyEqual(feval(mexName, altitude, p), env.airDensity(altitude, p), "AbsTol", 1e-12);
            end
            table = [1.225, 0.736116];   % 5000 m: the constant, the ISA table
            testCase.verifyEqual(feval(mexName, 5000, p), table(Level + 1), "RelTol", 1e-5);
        end
    end
end
