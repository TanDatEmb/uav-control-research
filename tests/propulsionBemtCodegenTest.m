classdef propulsionBemtCodegenTest < matlab.unittest.TestCase
    % Code generation of the bemt functions (issue #60): the MEX files match MATLAB within 1e-12, plus one hover value.
    % The blade data are a compile-time constant, as the propeller parameters in the model (ADR-0005 D31).

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "src")));
            testCase.assumeTrue(license("test", "MATLAB_Coder") == 1 && ~isempty(which("codegen")), "MATLAB Coder needed");
        end
    end

    methods (Test)
        function functionsGenerateAndMatchMatlab(testCase)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(fixture.Folder));
            b = propulsion.bemtCalibration(8.54858e-6, 0.016 * 8.54858e-6, 1.225, 0.1397, 0.0911, 5.7, 1.15);
            codegen("-config:mex", "propulsion.bemtThrustTorque", "-args", {0, 0, 0, 1.225, coder.Constant(b)}, "-o", "bemtMex");
            codegen("-config:mex", "propulsion.rollingMoment", "-args", {0, zeros(3, 1), 1, 1e-6}, "-o", "rollMex");
            testCase.addTeardown(@() clear("bemtMex", "rollMex"));

            testCase.verifyEqual(bemtMex(1000, 0, 0, 1.225, b), 8.54858, "AbsTol", 1e-10);
            testCase.verifyEqual(rollMex(1000, [5; 0; 0], -1, 1e-6), [5e-3; 0; 0], "AbsTol", 1e-15);
            stream = RandStream("mt19937ar", "Seed", 60);
            for k = 1:500
                omega = 1000 * rand(stream) * (mod(k, 10) > 0) + 0.5 * (mod(k, 10) == 0);
                climb = 20 * (rand(stream) - 0.5);
                inPlane = 10 * rand(stream);
                [T, Q, valid] = propulsion.bemtThrustTorque(omega, climb, inPlane, 1.1, b);
                [TC, QC, validC] = bemtMex(omega, climb, inPlane, 1.1, b);
                testCase.verifyEqual([TC, QC], [T, Q], "AbsTol", 1e-12);
                testCase.verifyEqual(validC, valid);
            end
        end
    end
end
