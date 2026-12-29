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
            t = ""; for h = findall(f, "Type", "tiledlayout")', t = t + newline + string(h.Subtitle.String); end
            for h = findall(f, "Type", "text")', t = t + newline + strjoin(string(h.String), newline); end
        end
    end

    methods (Test)
        function oneFlight(testCase)
            report = eval.controlQuality(evalControlQualityTest.madeUpLog());
            f = viz.controlQuality(report);
            testCase.addTeardown(@() delete(f));
            testCase.verifyEqual(string(f.Visible), "off");
            north = ancestor(findall(f, "Type", "text", "String", "Position north"), "axes");
            curve = findobj(north, "Type", "line", "LineStyle", "-");
            step = report.loops(10).step(1);
            testCase.assertNumElements(curve, 1);
            testCase.verifyEqual(curve.YData', step.response, "the bold line is the average of the report");
            shade = findobj(north, "Type", "image");
            testCase.assertNumElements(shade, 1);
            [~, most] = max(shade.AlphaData(:, end));   % where the responses end
            height = linspace(shade.YData(1), shade.YData(2), size(shade.AlphaData, 1));
            testCase.verifyEqual(height(most), step.final, "AbsTol", 0.03, "the shade is darkest at the final value");
            testCase.verifySubstring(vizControlQualityTest.words(north), sprintf("overshoot %.1f %%", step.overshoot_pct));
            testCase.verifySubstring(vizControlQualityTest.words(north), "settling 2 %");
            east = ancestor(findall(f, "Type", "text", "String", "Velocity east"), "axes");
            testCase.verifyEmpty(findobj(east, "Type", "line"));
            testCase.verifySubstring(vizControlQualityTest.words(east), report.loops(8).step(1).reason);
        end

        function everyTextFollowsTheFlight(testCase)
            % The same call on another flight: other figures, other reasons, nothing left from the first one.
            log = evalControlQualityTest.madeUpLog(); shown = strings(1, 2);
            other = log; s = other.signals;
            s.vehicle_local_position.x = 5 + 0.7 * (s.vehicle_local_position.x - 5);    % stays 30 % short
            s.trajectory_setpoint.position(:, 3) = -3; s.vehicle_local_position.z(:) = -3;   % no command down
            s.actuator_motors.control(:, 1:4) = 0.5;                                     % no motor at its limit
            other.signals = s; flights = {log, other}; reason = "no command on this axis";
            for i = 1:2
                f = viz.controlQuality(eval.controlQuality(flights{i})); testCase.addTeardown(@() delete(f));
                at = @(name) vizControlQualityTest.words(ancestor(findall(f, "Type", "text", "String", name), "axes"));
                north = at("Position north"); down = at("Position down"); shown(i) = vizControlQualityTest.words(f);
                found = double(extractBetween(north, ", at ", " % of the command"));
                testCase.verifyEqual(found, 100 - 30 * (i - 1), "AbsTol", 1);
                testCase.verifyEqual(contains(down, reason), i == 2);
                testCase.verifyEqual(contains(down, "overshoot"), i == 1);
            end
            testCase.verifyEqual(contains(shown, "% (10.0 s)"), [true false], "a motor at its limit for 10 of 108 s");
            testCase.verifyFalse(any(contains(shown, "dashed")), "no line of large commands, so none is explained");
        end

        function largeCommandsAreNamed(testCase)
            report = eval.controlQuality(evalControlQualityTest.madeUpLog());
            small = report.loops(10).step; large = small; small.size = "small"; large.size = "large"; large.response = 0.9 * small.response;
            none = small; none.reason = "command too small";
            report.loops(10).step = [small, large]; report.loops(12).step = [none, large];
            f = viz.controlQuality(report); testCase.addTeardown(@() delete(f));
            part = @(name) ancestor(findall(f, "Type", "text", "String", name), "axes");
            dashed = findobj(part("Position north"), "Type", "line", "LineStyle", "--");
            testCase.assertNumElements(dashed, 1);
            testCase.verifyEqual(dashed.YData', large.response);
            testCase.verifySubstring(vizControlQualityTest.words(f), "dashed: average of the large commands");
            testCase.verifyFalse(contains(vizControlQualityTest.words(part("Position north")), "large commands only"));
            testCase.verifySubstring(vizControlQualityTest.words(part("Position down")), "large commands only");
            testCase.verifySubstring(vizControlQualityTest.words(part("Position down")), "small: command too small");
            testCase.verifySubstring(vizControlQualityTest.words(part("Position north")), "large, ");
        end

        function theLineSaysWhyThereIsNoSettlingTime(testCase)
            report = eval.controlQuality(evalControlQualityTest.madeUpLog());
            report.loops(10).step(1).settle_s = NaN; report.loops(12).step(1).settle_s = Inf;
            f = figure("Visible", "off"); testCase.addTeardown(@() delete(f));
            testCase.verifySameHandle(viz.controlQuality(report, Parent = f), f);
            testCase.verifySubstring(vizControlQualityTest.words(f), "settling 2 %: too uncertain");
            testCase.verifySubstring(vizControlQualityTest.words(f), "not within 2 % after 7 s");
        end
    end
end
