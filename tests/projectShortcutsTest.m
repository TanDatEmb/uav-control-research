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
                openProject(testCase.Root);
                cd(before);   % the runner finds the next tests from its folder
                testCase.addTeardown(@() close(matlab.project.rootProject));   % a test opens it again: another handle
            end
            testCase.assertEqual(matlab.project.rootProject().RootFolder, testCase.Root, "another project is open");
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
            testCase.verifyEqual(testCase.shortcuts(testCase.Root), sortrows(testCase.Expected));
            testCase.verifyTrue(all(isfile(fullfile(testCase.Root, testCase.Expected(:, 3)))));
        end

        function theScriptRepairsTheShortcutsOfItsOwnProjectOnly(testCase)
            before = pwd;
            testCase.addTeardown(@() testCase.reopen(before));   % runs last
            close(matlab.project.rootProject);
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            root = string(fixture.Folder);
            testCase.addTeardown(@cd, before);   % out of the folder before it is deleted
            for file = [testCase.Expected(:, 3)', "extra.m"]
                [~, ~] = mkdir(fileparts(fullfile(root, file)));
                writelines("x = 1;", fullfile(root, file));
            end
            project = matlab.project.createProject(root);
            testCase.addTeardown(@() close(project));
            for file = ["extra.m", testCase.Expected(1, 3)]   % one too many, and one with the default name and group
                addFile(project, fullfile(root, file));
                addShortcut(project, fullfile(root, file));
            end
            original = fullfile(testCase.Root, "tools", "create_shortcuts.m");
            cd(fileparts(original));
            testCase.verifyError(@() create_shortcuts(), "create_shortcuts:project");
            testCase.verifyNumElements(project.Shortcuts, 2, "nothing changed");
            copyfile(original, fullfile(root, "tools"));
            cd(fullfile(root, "tools"));
            clear("create_shortcuts");
            missing = fullfile(root, testCase.Expected(2, 3));
            movefile(missing, missing + ".away");
            testCase.verifyError(@() create_shortcuts(), "create_shortcuts:file");
            testCase.verifyNumElements(project.Shortcuts, 2, "nothing changed");
            movefile(missing + ".away", missing);

            for run = 1:2   % the second run changes nothing
                create_shortcuts();
                testCase.verifyEqual(testCase.shortcuts(root), sortrows(testCase.Expected));
            end
        end

        function flyPlotAndReplayACase(testCase)
            open = findall(groot, "Type", "figure");
            testCase.addTeardown(@() close(setdiff(findall(groot, "Type", "figure"), open)));
            drawn = @() setdiff(findall(groot, "Type", "figure"), open);

            testCase.answerDialog("OK", "roll_step");
            testCase.runShortcut("fly_chosen_case");

            flight = evalin("base", "last_flight");
            testCase.assertEqual(flight.name, "roll_step");
            testCase.assertEqual(flight.log.time_s(end), 4, "AbsTol", 1e-9);
            testCase.assertNumElements(drawn(), 1);
            close(drawn());
            flight.name = "projectShortcutsTest";   % its own video file
            assignin("base", "last_flight", flight);

            testCase.runShortcut("plot_last_flight");

            testCase.assertNumElements(drawn(), 1);
            testCase.verifyNumElements(findall(drawn(), "Type", "axes"), 9);

            pattern = fullfile(testCase.Root, "results", "replay_projectShortcutsTest.*");
            delete(pattern);   % of an interrupted run
            testCase.addTeardown(@() delete(pattern));
            variables = string(evalin("base", "who"));

            text = testCase.runShortcut("replay_last_flight");

            testCase.verifyEmpty(setdiff(string(evalin("base", "who")), [variables; "ans"]), "no variable left behind");
            video = dir(pattern);
            testCase.assertNumElements(video, 1);
            file = fullfile(video.folder, video.name);
            testCase.verifySubstring(text, file);
            testCase.verifyEqual(VideoReader(file).NumFrames, 4 * 30);
        end

        function aCancelledDialogKeepsTheLastFlight(testCase)
            assignin("base", "last_flight", "kept");
            variables = string(evalin("base", "who"));
            testCase.answerDialog("Cancel", "");
            testCase.runShortcut("fly_chosen_case");
            testCase.verifyEqual(evalin("base", "last_flight"), "kept");
            testCase.verifyEmpty(setdiff(string(evalin("base", "who")), [variables; "ans"]), "no variable left behind");
        end

        function plotAndReplayNeedAFlight(testCase)
            for name = ["plot_last_flight", "replay_last_flight"]
                testCase.verifyError(@() testCase.runShortcut(name), "shortcuts:noFlight");
                assignin("base", "last_flight", []);
                testCase.verifyError(@() testCase.runShortcut(name), "shortcuts:noFlight");
                evalin("base", "clear last_flight");
            end
        end

        function anUnknownCaseIsRejected(testCase)
            testCase.verifyError(@() fly_case("no_such_case"), "fly_case:name");
            testCase.verifyError(@() fly_case(["roll_step", "no_such_case"]), "MATLAB:validation:IncompatibleSize");
        end
    end

    methods
        function reopen(testCase, folder)
            openProject(testCase.Root);
            cd(folder);
            clear("create_shortcuts");
        end

        function found = shortcuts(~, root)
            all = matlab.project.rootProject().Shortcuts;
            found = sortrows([string({all.Group})', string({all.Name})', ...
                replace(extractAfter(string({all.File})', root + filesep), filesep, "/")]);
        end

        function answerDialog(testCase, button, choice)
            % Press a button of the case dialog once it is open. The dialog blocks, so a timer does it.
            clicker = timer("ExecutionMode", "fixedSpacing", "Period", 0.5, "TasksToExecute", 240, ...
                "TimerFcn", @(source, ~) projectShortcutsTest.press(source, button, choice));
            testCase.addTeardown(@() delete(clicker));
            testCase.addTeardown(@() stop(clicker));
            start(clicker);
        end

        function text = runShortcut(testCase, name)
            file = fullfile(testCase.Root, "tools", "shortcuts", name + ".m");
            text = evalc("evalin('base', ""run('"" + file + ""')"")");
        end
    end

    methods (Static)
        function press(clicker, button, choice)
            dialog = findall(groot, "Type", "figure", "Name", "Fly a case");
            if isempty(dialog), return, end
            closeAnyway = onCleanup(@() delete(dialog(isvalid(dialog))));   % a dialog that stays open would block the run
            stop(clicker);
            list = findall(dialog, "Style", "listbox");
            if choice ~= "", list.Value = find(string(list.String) == choice); end
            pressed = findall(dialog, "Style", "pushbutton", "String", button);
            feval(pressed.Callback{1}, pressed, [], pressed.Callback{2:end});   % listdlg: {function, listbox}
        end
    end
end
