classdef projectShortcutsTest < matlab.unittest.TestCase
    % The project shortcuts (tools/create_shortcuts.m, issue #102) and the scripts behind them. The scripts run in the
    % base workspace, as they do from the toolstrip.

    properties (Constant)
        Expected = [ ...   % group, name, file
            "Fly", "Fly first flight", "tools/shortcuts/fly_first_flight.m"; ...
            "Fly", "Fly a case...", "tools/shortcuts/fly_chosen_case.m"; ...
            "Fly", "Run campaign", "tools/shortcuts/fly_campaign.m"; ...
            "Last flight", "Plot last flight", "tools/shortcuts/plot_last_flight.m"; ...
            "Last flight", "3D replay", "tools/shortcuts/replay_last_flight.m"; ...
            "Model", "Open model", "models/uav_first_flight.slx"; ...
            "Model", "Rebuild model", "tools/shortcuts/rebuild_model.m"; ...
            "Model", "Full check (about 1 h)", "tools/check.m"]
    end

    properties
        Root
    end

    methods (TestClassSetup)
        function openTheProject(testCase)
            testCase.Root = string(fileparts(fileparts(mfilename("fullpath"))));
            if isempty(matlab.project.rootProject)
                before = pwd;
                project = openProject(testCase.Root);
                cd(before);   % the runner finds the next tests from its folder
                testCase.addTeardown(@() close(project));
            end
        end
    end

    methods (TestMethodSetup)
        function keepTheFlightOfTheUser(testCase)
            if evalin("base", "exist('last_flight', 'var')")
                testCase.addTeardown(@assignin, "base", "last_flight", evalin("base", "last_flight"));
            else
                testCase.addTeardown(@evalin, "base", "clear last_flight");
            end
            evalin("base", "clear last_flight");
        end
    end

    methods (Test)
        function theProjectHasExactlyTheseShortcuts(testCase)
            shortcuts = matlab.project.rootProject().Shortcuts;
            found = [string({shortcuts.Group})', string({shortcuts.Name})', ...
                extractAfter(string({shortcuts.File})', testCase.Root + filesep)];

            testCase.verifyEqual(sortrows(found), sortrows(testCase.Expected));
            testCase.verifyTrue(all(isfile(fullfile(testCase.Root, testCase.Expected(:, 3)))));
        end

        function plotAndReplayShowTheLastFlight(testCase)
            flight = fly_case("roll_step");
            testCase.assertEqual(flight.name, "roll_step");
            testCase.assertEqual(flight.log.time_s(end), 4, "AbsTol", 1e-9);
            flight.name = "projectShortcutsTest";   % its own video file
            assignin("base", "last_flight", flight);
            open = findall(groot, "Type", "figure");
            testCase.addTeardown(@() close(setdiff(findall(groot, "Type", "figure"), open)));

            testCase.runShortcut("plot_last_flight");

            drawn = setdiff(findall(groot, "Type", "figure"), open);
            testCase.assertNumElements(drawn, 1);
            testCase.verifyNumElements(findall(drawn, "Type", "axes"), 9);

            text = testCase.runShortcut("replay_last_flight");

            video = dir(fullfile(testCase.Root, "results", "replay_projectShortcutsTest.*"));
            testCase.assertNumElements(video, 1);
            file = fullfile(video.folder, video.name);
            testCase.addTeardown(@() delete(file));
            testCase.verifySubstring(text, file);
            testCase.verifyEqual(VideoReader(file).NumFrames, 4 * 30);
        end

        function plotAndReplayNeedAFlight(testCase)
            for name = ["plot_last_flight", "replay_last_flight"]
                testCase.verifyError(@() testCase.runShortcut(name), "shortcuts:noFlight");
            end
        end

        function anUnknownCaseIsRejected(testCase)
            testCase.verifyError(@() fly_case("no_such_case"), "fly_case:name");
        end
    end

    methods
        function text = runShortcut(testCase, name)
            file = fullfile(testCase.Root, "tools", "shortcuts", name + ".m");
            text = evalc("evalin('base', ""run('"" + file + ""')"")");
        end
    end
end
