classdef timeHelpersTest < matlab.unittest.TestCase
    % util.timeUsToS and util.timeSToUs (ADR-0004 D24, issue #49): the only uint64 time arithmetic in the repo.
    % uint64 subtraction saturates at 0 and uint64 mixed with double rounds, so seconds are derived through these
    % two functions. Hand values: 250 us = 2.5e-4 s, 1e9 us = 1000 s.

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "src")));
        end
    end

    methods (Test)
        function handValues(testCase)
            testCase.verifyEqual(util.timeUsToS(uint64(250)), 0.00025);
            testCase.verifyEqual(util.timeUsToS(uint64(1e9)), 1000);
            testCase.verifyEqual(util.timeUsToS(uint64(0)), 0);
            testCase.verifyEqual(util.timeSToUs(0.00025), uint64(250));
            testCase.verifyEqual(util.timeSToUs(1000), uint64(1e9));
            testCase.verifyClass(util.timeSToUs(1), "uint64");
            testCase.verifyClass(util.timeUsToS(uint64(1)), "double");
        end

        function timeHelpersRoundTrip(testCase)
            % Every point of the 250 us grid up to 1e9 us (1000 s) survives us -> s -> us exactly.
            us = uint64(0):uint64(250):uint64(1e9);
            s = util.timeUsToS(us);

            testCase.verifyEqual(util.timeSToUs(s), us);
            testCase.verifyEqual(size(s), size(us), "shape is kept");
            % and every second value on the grid survives s -> us -> s bit for bit
            grid = (0:4000000) * 0.00025;
            testCase.verifyEqual(util.timeUsToS(util.timeSToUs(grid)), (0:4000000) / 4000, "AbsTol", 0);
        end

        function earlierMinusLaterIsNegative(testCase)
            earlier = uint64(1000);
            later = uint64(2000);

            testCase.verifyEqual(earlier - later, uint64(0), "raw uint64 subtraction saturates: why the helpers exist");
            testCase.verifyEqual(util.timeUsToS(earlier) - util.timeUsToS(later), -0.001, "AbsTol", 0);
            testCase.verifyLessThan(util.timeUsToS(earlier) - util.timeUsToS(later), 0);
        end

        function roundsToTheNearestMicrosecond(testCase)
            testCase.verifyEqual(util.timeSToUs(0.0002500004), uint64(250));
            testCase.verifyEqual(util.timeSToUs(0.0002504), uint64(250));
            testCase.verifyEqual(util.timeSToUs(0.0002506), uint64(251));
            testCase.verifyEqual(util.timeSToUs(2.5e-7), uint64(0), "below half a microsecond");
        end

        function rejectsBadInput(testCase)
            testCase.verifyError(@() util.timeUsToS(250), "util:type");            % double, not uint64
            testCase.verifyError(@() util.timeUsToS(uint32(250)), "util:type");
            testCase.verifyError(@() util.timeUsToS("250"), "util:type");
            testCase.verifyError(@() util.timeSToUs(single(1)), "util:type");
            testCase.verifyError(@() util.timeSToUs(uint64(1)), "util:type");
            testCase.verifyError(@() util.timeSToUs(1 + 1i), "util:type");
            testCase.verifyError(@() util.timeSToUs(-1e-6), "util:range");          % negative time
            testCase.verifyError(@() util.timeSToUs(NaN), "util:range");
            testCase.verifyError(@() util.timeSToUs(Inf), "util:range");
            testCase.verifyError(@() util.timeSToUs(1e10 + 1), "util:range");       % above 2^53 us: not exact as double
            testCase.verifyEqual(util.timeSToUs(9e9), uint64(9e15), "still exact below 2^53 us");
        end
    end
end
