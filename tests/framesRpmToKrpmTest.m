classdef framesRpmToKrpmTest < matlab.unittest.TestCase
    % frames.rpmToKrpm: motor speeds on the charts page (issue #322).

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "src")));
        end
    end

    methods (Test)
        function knownSpeeds(testCase)
            testCase.verifyEqual(frames.rpmToKrpm([0 1000 12500 -250]), [0 1 12.5 -0.25]);
        end

        function keepsShape(testCase)
            testCase.verifyEqual(size(frames.rpmToKrpm(zeros(4, 1))), [4 1]);
        end

        function rejectsNonDoubleOrComplex(testCase)
            testCase.verifyError(@() frames.rpmToKrpm(single(1)), "frames:type");
            testCase.verifyError(@() frames.rpmToKrpm(1 + 1i), "frames:type");
        end
    end
end
