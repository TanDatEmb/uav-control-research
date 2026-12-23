classdef propulsionPropellerTableCodegenTest < matlab.unittest.TestCase
    % Code generation of the propeller table functions (issue #155): each MEX matches MATLAB within 1e-12, plus one hand
    % value. The tables are compile-time constants, as the propeller parameters in the model (non-tunable, ADR-0005 D31).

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
            J = [0; 0.2; 0.5; 0.8];
            cT = [0.10; 0.09; 0.06; 0.01];
            cP = [0.040; 0.042; 0.036; 0.016];
            codegen("-config:mex", "propulsion.advanceRatio", "-args", {0, 0, 0.25}, "-o", "ratioMex");
            codegen("-config:mex", "propulsion.propellerCoefficients", "-args", ...
                {0, coder.Constant(J), coder.Constant(cT), coder.Constant(cP)}, "-o", "tableMex");
            codegen("-config:mex", "propulsion.propellerThrustTorque", "-args", {0, 0, 1.225, 0, 0.25}, "-o", "thrustMex");
            testCase.addTeardown(@() clear("ratioMex", "tableMex", "thrustMex"));

            [t, p, valid] = tableMex(0.1, J, cT, cP);
            testCase.verifyEqual([t, p], [0.095, 0.041], "AbsTol", 1e-15);
            testCase.verifyTrue(valid);
            [T, Q] = thrustMex(0.1, 0.04, 1.2, 200 * pi, 0.25);
            testCase.verifyEqual([T, Q], [4.6875, 46.875 / (200 * pi)], "AbsTol", 1e-12);
            testCase.verifyEqual([ratioMex(5, 0, 0.25), ratioMex(5, 0.5, 0.25)], [0, 0]);

            stream = RandStream("mt19937ar", "Seed", 155);
            for k = 1:300
                omega = 1000 * rand(stream);
                climb = 30 * (rand(stream) - 0.3);
                ratio = propulsion.advanceRatio(climb, omega, 0.25);
                testCase.verifyEqual(ratioMex(climb, omega, 0.25), ratio, "RelTol", 1e-12);
                [t, p, valid] = propulsion.propellerCoefficients(ratio, J, cT, cP);
                [tC, pC, validC] = tableMex(ratio, J, cT, cP);
                testCase.verifyEqual([tC, pC], [t, p], "AbsTol", 1e-12);
                testCase.verifyEqual(validC, valid);
                [T, Q] = propulsion.propellerThrustTorque(t, p, 1.1, omega, 0.25);
                [TC, QC] = thrustMex(t, p, 1.1, omega, 0.25);
                testCase.verifyEqual([TC, QC], [T, Q], "AbsTol", 1e-12);
            end
        end
    end
end
