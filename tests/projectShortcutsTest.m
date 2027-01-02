classdef projectShortcutsTest < matlab.unittest.TestCase
    % The project shortcuts (tools/create_shortcuts.m, issue #102) and the scripts behind them. The scripts run in the
    % base workspace, as they do from the toolstrip.

    properties (Constant)
        Expected = [ ...   % group, name, file
            "Fly", "Fly first flight", "tools/shortcuts/fly_first_flight.m"; ...
            "Fly", "Fly a case...", "tools/shortcuts/fly_chosen_case.m"; ...
            "Fly", "Run campaign", "tools/shortcuts/fly_campaign.m"; ...
            "Last flight", "Analyze last flight", "tools/shortcuts/analyze_last_flight_shortcut.m"; ...
            "Last flight", "Plot last flight", "tools/shortcuts/plot_last_flight.m"; ...
            "Last flight", "3D replay", "tools/shortcuts/replay_last_flight.m"; ...
            "Model", "Project home", "tools/shortcuts/show_project_home.m"; ...
            "Model", "Flight setup", "tools/shortcuts/flight_setup.m"; ...
            "Model", "Home at start on/off", "tools/shortcuts/toggle_home_at_start.m"; ...
            "Model", "Open model", "models/uav_first_flight.slx"; ...
            "Model", "Full check (about 1 h)", "tools/check.m"]
        AtStart = "tools/shortcuts/home_at_project_start.m"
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
            if evalin("base", "exist('out', 'var')")   % the result of the Run button is a flight too (#358)
                testCase.addTeardown(@assignin, "base", "out", evalin("base", "out"));
            else
                testCase.addTeardown(@evalin, "base", "clear out");
            end
            evalin("base", "clear out");
        end
    end

    methods (Test)
        function theProjectHasExactlyTheseShortcuts(testCase)
            testCase.verifyEqual(testCase.shortcuts(testCase.Root), sortrows(testCase.Expected));
            testCase.verifyTrue(all(isfile(fullfile(testCase.Root, testCase.Expected(:, 3)))));
        end

        function theHomePageOpensWithTheProject(testCase)
            % The project runs its startup files however it is opened; startup.m runs only when MATLAB starts in this folder.
            files = string(matlab.project.rootProject().StartupFiles);
            testCase.verifyEqual(nnz(files == fullfile(testCase.Root, testCase.AtStart)), 1);
        end

        function theScriptRepairsTheShortcutsOfItsOwnProjectOnly(testCase)
            before = pwd;
            testCase.addTeardown(@() testCase.reopen(before));   % runs last
            close(matlab.project.rootProject);
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            root = string(fixture.Folder);
            testCase.addTeardown(@cd, before);   % out of the folder before it is deleted
            for file = [testCase.Expected(:, 3)', testCase.AtStart, "extra.m"]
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
                testCase.verifyEqual(string(project.StartupFiles), fullfile(root, testCase.AtStart));
            end
        end

        function flyPlotAndReplayACase(testCase)
            open = findall(groot, "Type", "figure");
            testCase.addTeardown(@() close(setdiff(findall(groot, "Type", "figure"), open)));
            drawn = @() setdiff(findall(groot, "Type", "figure"), open);

            testCase.answerDialog("roll_step");
            testCase.runShortcut("fly_chosen_case");

            flight = evalin("base", "last_flight");
            testCase.assertEqual(flight.name, "roll_step");
            testCase.assertEqual(flight.log.time_s(end), 4, "AbsTol", 1e-9);
            testCase.assertNumElements(drawn(), 1);
            close(drawn());
            assignin("base", "last_flight", flight);

            testCase.runShortcut("plot_last_flight");

            testCase.assertNumElements(drawn(), 1);
            testCase.verifyNumElements(findall(drawn(), "Type", "axes"), 9);
            close(drawn());

            testCase.verifyTrue(all(isfield(flight, ["p", "k", "time"])), "a flight keeps what it was flown with (#358)");
            testCase.runShortcut("analyze_last_flight_shortcut");
            testCase.verifyNumElements(findall(drawn(), "Type", "figure", "Name", "Flight analysis"), 1);
            close(drawn());

            videos = @() dir(fullfile(testCase.Root, "results", "replay_*"));
            before = videos();
            variables = string(evalin("base", "who"));

            testCase.addTeardown(@() delete(timerfindall("Name", "replay3d")));
            testCase.addTeardown(@() delete(findall(groot, "Type", "figure", "Tag", "replay3d")));   % runs first and ends the timer
            testCase.runShortcut("replay_last_flight");

            testCase.verifyEmpty(setdiff(string(evalin("base", "who")), [variables; "ans"]), "no variable left behind");
            testCase.verifyNumElements(timerfindall("Name", "replay3d"), 1, "plays on after the shortcut");
            testCase.verifyNumElements(findall(drawn(), "Tag", "replay3d"), 1);
            testCase.verifyEqual(videos(), before, "a video only on request");
        end

        function tuneGainsOpensTheTuningPanel(testCase)
            model = "uav_first_flight";
            wasOpen = bdIsLoaded(model);
            panel = @() findall(groot, "Type", "figure", "Tag", "tuning");
            if ~wasOpen, testCase.addTeardown(@() close_system(model, 0)); end
            testCase.addTeardown(@() delete(panel()));
            for press = 1:2   % the second press does not open a second one
                testCase.runShortcut("tune_gains");
                testCase.assertNumElements(panel(), 1);
            end
            testCase.verifyTrue(bdIsLoaded(model));
            testCase.verifyNotEmpty(findall(panel(), "Tag", "fly"));
        end

        function flightSetupOpensTheWindowAndOldShortcutsAreGone(testCase)
            model = "uav_first_flight";
            wasOpen = bdIsLoaded(model);
            if ~wasOpen, testCase.addTeardown(@() close_system(model, 0)); end
            window = @() findall(groot, "Type", "figure", "Tag", "setup");
            testCase.addTeardown(@() delete(window()));
            for press = 1:2   % the second press does not open a second one
                testCase.runShortcut("flight_setup");
                testCase.assertNumElements(window(), 1);
            end
            testCase.verifyNotEmpty(findall(window(), "Tag", "page"));
            names = string({matlab.project.rootProject().Shortcuts.Name});
            testCase.verifyEmpty(intersect(names, ["Tune gains", "Vehicle configuration"]));
            testCase.verifyTrue(isfile(fullfile(testCase.Root, "tools", "shortcuts", "tune_gains.m")), "the old scripts stay");
        end

        function vehicleConfigurationOpensWithTheProjectJustOpened(testCase)
            % A project that was just opened has only its root on the path: no src/ or config/ (issue #395).
            originalPath = path;
            testCase.addTeardown(@path, originalPath);
            onPath = string(strsplit(path, pathsep));
            folders = [fullfile(testCase.Root, "src"), string(strsplit(genpath(fullfile(testCase.Root, "config")), pathsep))];
            present = intersect(folders(strlength(folders) > 0), onPath);
            if ~isempty(present), rmpath(char(join(present, pathsep))); end
            testCase.assertEmpty(which("rigid_body_params"), "the config folders are off the path");
            testCase.assertEmpty(which("propulsion.motorAxes"), "src is off the path");
            model = "uav_first_flight";
            wasOpen = bdIsLoaded(model);
            if ~wasOpen, testCase.addTeardown(@() close_system(model, 0)); end
            panel = @() findall(groot, "Type", "figure", "Tag", "vehicle");
            testCase.assertEmpty(panel(), "no panel is open before");
            testCase.addTeardown(@() delete(panel()));
            testCase.runShortcut("vehicle_configuration");
            testCase.verifyNumElements(panel(), 1);
            testCase.verifyNotEmpty(which("rigid_body_params"));
        end

        function aCancelledDialogKeepsTheLastFlight(testCase)
            assignin("base", "last_flight", "kept");
            variables = string(evalin("base", "who"));
            testCase.answerDialog("");
            testCase.runShortcut("fly_chosen_case");
            testCase.verifyEqual(evalin("base", "last_flight"), "kept");
            testCase.verifyEmpty(setdiff(string(evalin("base", "who")), [variables; "ans"]), "no variable left behind");
        end

        function plotAndReplayNeedAFlight(testCase)
            for name = ["plot_last_flight", "replay_last_flight", "analyze_last_flight_shortcut"]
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

        function answerDialog(testCase, choice)
            % A listdlg of the test that picks the case choice, or none for "": the real one is an error in -batch.
            stub = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder;
            writelines(["function chosen = listdlg(~, names, varargin)"; "chosen = find(names == """ + choice + """);"; "end"], ...
                fullfile(stub, "listdlg.m"));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(stub));
            testCase.assertEqual(string(which("listdlg")), string(fullfile(stub, "listdlg.m")));
        end

        function text = runShortcut(testCase, name)
            file = fullfile(testCase.Root, "tools", "shortcuts", name + ".m");
            text = evalc("evalin('base', ""run('"" + file + ""')"")");
        end
    end
end
