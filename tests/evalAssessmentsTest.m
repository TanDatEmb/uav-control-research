classdef evalAssessmentsTest < matlab.unittest.TestCase
    % src/+eval temporal assessments on synthetic signals with hand answers (issue #99): withinBand, neverExceeds, whenThen.
    % Every assessment returns pass, worst_value and worst_time_s. Times are exact sample times of the signals below.

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "src")));
        end
    end

    methods (Test)
        function bandHoldsAndReportsTheClosestSample(testCase)
            % Inside [-1, 2]: margins 1, 0.25 (at 2 s, upper side), 0.5: the closest sample is the worst one.
            a = eval.withinBand([1; 2; 3], [0; 1.75; -0.5], [-1 2], [1 3]);
            testCase.verifyEqual(a, struct("pass", true, "worst_value", 1.75, "worst_time_s", 2));
        end

        function bandReportsTheClosestSampleAtTheLowerSide(testCase)
            a = eval.withinBand([1; 2; 3], [0; 1; -0.75], [-1 2], [1 3]);
            testCase.verifyEqual(a, struct("pass", true, "worst_value", -0.75, "worst_time_s", 3));
        end

        function bandFailsAboveAndReportsTheLargestViolation(testCase)
            % 0.5 above at 2 s, 0.25 below at 3 s.
            a = eval.withinBand([1; 2; 3], [0; 2.5; -1.25], [-1 2], [1 3]);
            testCase.verifyEqual(a, struct("pass", false, "worst_value", 2.5, "worst_time_s", 2));
        end

        function bandFailsBelowAndReportsTheLargestViolation(testCase)
            a = eval.withinBand([1; 2; 3], [0; 2.25; -1.5], [-1 2], [1 3]);
            testCase.verifyEqual(a, struct("pass", false, "worst_value", -1.5, "worst_time_s", 3));
        end

        function bandLimitsBelongToTheBand(testCase)
            testCase.verifyTrue(eval.withinBand([1; 2], [-1; 2], [-1 2], [1 2]).pass);
        end

        function bandReadsBothWindowEndsAndNothingOutside(testCase)
            % 5 at 0 s and at 4 s are outside the window [1, 3]; the ends 1 s and 3 s are inside.
            t = (0:4)';
            testCase.verifyTrue(eval.withinBand(t, [5; 1; 0; 1; 5], [-1 1], [1 3]).pass);
            testCase.verifyEqual(eval.withinBand(t, [0; 5; 0; 0; 0], [-1 1], [1 3]).worst_time_s, 1);
            testCase.verifyEqual(eval.withinBand(t, [0; 0; 0; 5; 0], [-1 1], [1 3]).worst_time_s, 3);
        end

        function limitIsNotExceeded(testCase)
            a = eval.neverExceeds([0; 1; 2], [-7; 3; 2], 3);
            testCase.verifyEqual(a, struct("pass", true, "worst_value", 3, "worst_time_s", 1));
        end

        function limitIsExceededOnce(testCase)
            a = eval.neverExceeds([0; 1; 2; 3], [0; 3.5; 0; 3.25], 3);
            testCase.verifyEqual(a, struct("pass", false, "worst_value", 3.5, "worst_time_s", 1));
        end

        function worstOfEqualSamplesIsTheFirst(testCase)
            testCase.verifyEqual(eval.neverExceeds([0; 1; 2], [1; 4; 4], 3).worst_time_s, 1);
        end

        function infiniteLimitStillReportsTheLargestSample(testCase)
            a = eval.neverExceeds((0:4)', [9; 1; 2; 3; 9], Inf, [1 3]);
            testCase.verifyEqual(a, struct("pass", true, "worst_value", 3, "worst_time_s", 3));
        end

        function windowEndsSurviveRounding(testCase)
            % 3 * 0.1 is above 0.3 by 1 ulp: the sample at 0.3 s still belongs to a window that ends or starts there.
            t = (0:10)' * 0.1;
            y = double((0:10)' == 3);
            testCase.verifyEqual(eval.neverExceeds(t, y, 0.5, [0 0.3]).worst_value, 1);
            testCase.verifyEqual(eval.neverExceeds(t, y, 0.5, [0.3 1]).worst_value, 1);
        end

        function firstOfEqualWorstOnesIsReported(testCase)
            testCase.verifyEqual(eval.withinBand([1; 2; 3], [0; 1; -1], [-1 1], [1 3]).worst_time_s, 2);
            t = (0:7)';
            testCase.verifyEqual(eval.whenThen(t, t == 1 | t == 4, t == 2 | t == 5, 1).worst_time_s, 1);
        end

        function limitIsCheckedInTheWindowOnly(testCase)
            a = eval.neverExceeds((0:4)', [9; 1; 2; 1; 9], 3, [1 3]);
            testCase.verifyEqual(a, struct("pass", true, "worst_value", 2, "worst_time_s", 2));
        end

        function responseInTimeForEveryTrigger(testCase)
            % A rises at 1 s and 5 s, B is true from 3 s to 4 s and from 6 s: delays 2 s and 1 s; the longest is the worst.
            t = (0:7)';
            a = eval.whenThen(t, t == 1 | t == 5, t == 3 | t == 4 | t >= 6, 2);
            testCase.verifyEqual(a, struct("pass", true, "worst_value", 2, "worst_time_s", 1));
        end

        function responseTooLateFails(testCase)
            t = (0:7)';
            a = eval.whenThen(t, t == 1 | t == 4, t == 2 | t == 7, 2);
            testCase.verifyEqual(a, struct("pass", false, "worst_value", 3, "worst_time_s", 4));
        end

        function responseBeforeTheTriggerDoesNotCount(testCase)
            t = (0:7)';
            a = eval.whenThen(t, t == 3, t <= 2, 10);
            testCase.verifyEqual(a, struct("pass", false, "worst_value", Inf, "worst_time_s", 3));
        end

        function responseAtTheTriggerHasNoDelay(testCase)
            t = (0:3)';
            a = eval.whenThen(t, t >= 1, t == 1, 0);
            testCase.verifyEqual(a, struct("pass", true, "worst_value", 0, "worst_time_s", 1));
        end

        function triggerIsTheRisingEdge(testCase)
            % A stays true from 1 s to 6 s: one trigger at 1 s, answered at 2 s, although B is false later while A holds.
            t = (0:7)';
            a = eval.whenThen(t, t >= 1 & t <= 6, t == 2, 1);
            testCase.verifyEqual(a, struct("pass", true, "worst_value", 1, "worst_time_s", 1));
        end

        function conditionTrueAtTheFirstSampleIsATrigger(testCase)
            t = (0:3)';
            testCase.verifyEqual(eval.whenThen(t, t == 0, t == 2, 1), struct("pass", false, "worst_value", 2, "worst_time_s", 0));
        end

        function assessmentWithoutATriggerIsAnError(testCase)
            % A silent pass would hide an event that never happened.
            t = (0:3)';
            testCase.verifyError(@() eval.whenThen(t, false(4, 1), true(4, 1), 1), "eval:noTrigger");
        end

        function badInputsAreRejected(testCase)
            t = (0:3)';
            y = zeros(4, 1);
            bad = {@() eval.withinBand(t, y(1:3), [-1 1], [0 3]), @() eval.withinBand(t, [0; NaN; 0; 0], [-1 1], [0 3]), ...
                @() eval.withinBand(flip(t), y, [-1 1], [0 3]), @() eval.withinBand(t, y, [1 -1], [0 3]), ...
                @() eval.withinBand(t, y, [-1 1], [0 4]), @() eval.withinBand(t, y, [-1 1], [-1 3]), ...
                @() eval.withinBand(t, y, [-1 1], [2 1]), @() eval.withinBand(t, y, [-1 1], [0.4 0.6]), ...
                @() eval.withinBand(t, y, [-1 NaN], [0 3]), @() eval.withinBand(t, y, [-1 1], [0 NaN]), ...
                @() eval.neverExceeds(t, y, NaN), @() eval.neverExceeds(t, y, [1 2]), ...
                @() eval.neverExceeds(t, [0; Inf; 0; 0], 1), @() eval.neverExceeds(t, y, 1, [0 4]), ...
                @() eval.whenThen(t, y, true(4, 1), 1), @() eval.whenThen(t, true(4, 1), true(3, 1), 1), ...
                @() eval.whenThen(t, true(4, 1), true(4, 1), -1), @() eval.whenThen(t, true(4, 1), true(4, 1), NaN), ...
                @() eval.whenThen(t, true(4, 1), false(4, 1), Inf), @() eval.whenThen(t, true(4, 1), true(4, 1), 1 + 1i), ...
                @() eval.withinBand(t, y, [-Inf Inf], [0 3]), @() eval.withinBand(t, y, [-1 1i], [0 3]), ...
                @() eval.withinBand(t, y, [-1 1], [0 3i]), @() eval.withinBand([false; true], [0; 0], [-1 1], [0 1]), ...
                @() eval.neverExceeds(t, y, 1i)};
            for k = 1:numel(bad)
                testCase.verifyError(bad{k}, "eval:input", func2str(bad{k}));
            end
        end
    end
end
