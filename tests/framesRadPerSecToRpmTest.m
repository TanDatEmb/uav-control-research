classdef framesRadPerSecToRpmTest < matlab.unittest.TestCase
    % frames.radPerSecToRpm: rotor speeds for the display (issue #200).

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "src")));
        end
    end

    methods (Test)
        function knownSpeeds(testCase)
            testCase.verifyEqual(frames.radPerSecToRpm([0 2*pi 100*pi -pi]), [0 60 3000 -30], "RelTol", 1e-15);
        end

        function keepsShape(testCase)
            testCase.verifyEqual(size(frames.radPerSecToRpm(zeros(4, 1))), [4 1]);
        end

        function rejectsNonDoubleOrComplex(testCase)
            testCase.verifyError(@() frames.radPerSecToRpm(single(1)), "frames:type");
            testCase.verifyError(@() frames.radPerSecToRpm(1 + 1i), "frames:type");
        end
    end
end
