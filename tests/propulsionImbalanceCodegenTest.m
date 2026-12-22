classdef propulsionImbalanceCodegenTest < matlab.unittest.TestCase
    % Code generation of the propeller imbalance functions (issue #153): each MEX matches MATLAB within 1e-12, plus one
    % hand value.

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
            codegen("-config:mex", "propulsion.rotorAngleStep", "-args", {0, 0, 1, 0.00025}, "-o", "angleMex");
            codegen("-config:mex", "propulsion.imbalanceForce", "-args", {0, 0, zeros(3, 1), 0, 0, 0}, "-o", "imbalanceMex");
            testCase.addTeardown(@() clear("angleMex", "imbalanceMex"));

            testCase.verifyEqual(imbalanceMex(pi / 2, 100, [0; 0; -1], 1, 1e-4, 0), [0; -1; 0], "AbsTol", 1e-12);
            stream = RandStream("mt19937ar", "Seed", 153);
            angleM = 0;
            angleC = 0;
            for k = 1:500
                omega = 1000 * rand(stream);
                spin = 2 * mod(k, 2) - 1;
                a = randn(stream, 3, 1);
                a = a / sqrt(sum(a.^2));
                angleM = propulsion.rotorAngleStep(angleM, omega, spin, 0.00025);
                angleC = angleMex(angleC, omega, spin, 0.00025);
                testCase.verifyEqual(angleC, angleM, "AbsTol", 1e-12);
                testCase.verifyEqual(imbalanceMex(angleM, omega, a, 0.016, 8e-6, 0.2), ...
                    propulsion.imbalanceForce(angleM, omega, a, 0.016, 8e-6, 0.2), "AbsTol", 1e-12);
            end
        end
    end
end
