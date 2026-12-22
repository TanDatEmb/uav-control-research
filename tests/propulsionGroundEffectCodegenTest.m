classdef propulsionGroundEffectCodegenTest < matlab.unittest.TestCase
    % Code generation of the ground effect and vortex-ring functions (issue #154): each MEX matches MATLAB within 1e-12,
    % plus one hand value each.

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
            codegen("-config:mex", "propulsion.groundEffectFactor", "-args", {0, zeros(3, 1), zeros(3, 1), 0.1397}, "-o", "groundMex");
            codegen("-config:mex", "propulsion.hoverInducedVelocity", "-args", {0, 1.225, 0.1397}, "-o", "inducedMex");
            codegen("-config:mex", "propulsion.inVortexRing", "-args", {0, 0}, "-o", "ringMex");
            testCase.addTeardown(@() clear("groundMex", "inducedMex", "ringMex"));

            testCase.verifyEqual(groundMex(2 * 0.1397 - 0.06, [0; 0; 1], [0.174; 0.174; -0.06], 0.1397), 64/63, "AbsTol", 1e-12);
            testCase.verifyEqual(inducedMex(5.061, 1.225, 0.1397), 5.80, "AbsTol", 5e-3);
            testCase.verifyEqual([ringMex(-5.8, 5.8), ringMex(-1, 5.8), ringMex(-12, 5.8)], [true, false, false]);

            stream = RandStream("mt19937ar", "Seed", 154);
            for k = 1:200
                height = 1.5 * rand(stream) - 0.1;
                down = randn(stream, 3, 1);
                down = down / sqrt(sum(down.^2));
                hub = 0.3 * randn(stream, 3, 1);
                testCase.verifyEqual(groundMex(height, down, hub, 0.1397), ...
                    propulsion.groundEffectFactor(height, down, hub, 0.1397), "AbsTol", 1e-12);
                thrust = 9 * rand(stream) - 0.5;
                vh = propulsion.hoverInducedVelocity(thrust, 1.225, 0.1397);
                testCase.verifyEqual(inducedMex(thrust, 1.225, 0.1397), vh, "AbsTol", 1e-12);
                climb = 15 * (rand(stream) - 0.8);
                testCase.verifyEqual(ringMex(climb, vh), propulsion.inVortexRing(climb, vh));
            end
        end
    end
end
