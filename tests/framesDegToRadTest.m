classdef framesDegToRadTest < matlab.unittest.TestCase
    % frames.degToRad: the shared degree to radian conversion (added in #52 for the rate controller's 400 deg/s term).

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "src")));
        end
    end

    methods (Test)
        function knownAngles(testCase)
            testCase.verifyEqual(frames.degToRad([0 90 180 360 -45]), [0 pi/2 pi 2*pi -pi/4], "AbsTol", 1e-15);
            testCase.verifyEqual(frames.degToRad(400), 6.981317007977318, "RelTol", 1e-15, "400 deg = 6.9813 rad");
        end

        function keepsShape(testCase)
            testCase.verifyEqual(size(frames.degToRad(zeros(3, 2))), [3 2]);
            testCase.verifyEqual(size(frames.degToRad([1; 2; 3])), [3 1]);
        end

        function rejectsNonDoubleOrComplex(testCase)
            testCase.verifyError(@() frames.degToRad(single(1)), "frames:type");
            testCase.verifyError(@() frames.degToRad("1"), "frames:type");
            testCase.verifyError(@() frames.degToRad(1 + 1i), "frames:type");
        end
    end
end
