classdef vizControlQualityTest < matlab.unittest.TestCase
    % viz.controlQuality on reports of a made-up log (issue #370).

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tests"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (Static)
        function t = words(f)
            t = strjoin(string(get(findall(f, "Type", "text"), "String")), newline);
        end
    end

    methods (Test)
        function oneFlight(testCase)
            report = eval.controlQuality(evalControlQualityTest.madeUpLog());
            f = viz.controlQuality(report);
            testCase.addTeardown(@() delete(f));
            testCase.verifyEqual(string(f.Visible), "off");
            north = ancestor(findall(f, "Type", "text", "String", "Position north"), "axes");
            curve = findobj(north, "Type", "line");
            testCase.verifyEqual(curve(1).YData', report.loops(10).step(1).response, "the curve is the one of the report");
            testCase.verifySubstring(vizControlQualityTest.words(north), sprintf("over %.0f %%", report.loops(10).step(1).overshoot_pct));
            east = ancestor(findall(f, "Type", "text", "String", "Velocity east"), "axes");
            testCase.verifyEmpty(findobj(east, "Type", "line"));
            testCase.verifySubstring(vizControlQualityTest.words(east), report.loops(8).step(1).reason);
        end

        function twoFlightsAndDifferentCommands(testCase)
            report = eval.controlQuality(evalControlQualityTest.madeUpLog());
            f = viz.controlQuality([report, report], ["before", "after"]);
            testCase.addTeardown(@() delete(f));
            testCase.verifySubstring(vizControlQualityTest.words(f), "before");
            testCase.verifyFalse(contains(vizControlQualityTest.words(f), "do not compare"));
            other = report; other.command_times_s(3) = other.command_times_s(3) + 1;
            g = viz.controlQuality([report, other], ["before", "after"]);
            testCase.addTeardown(@() delete(g));
            testCase.verifySubstring(vizControlQualityTest.words(g), "do not compare");
            testCase.verifyError(@() viz.controlQuality([report, report], "one name"), "viz:input");
        end
    end
end
