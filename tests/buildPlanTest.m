classdef buildPlanTest < matlab.unittest.TestCase
    % The build tasks of tools/repo_build_plan.m on a copy of the tracked files (issue #100, ADR-0006 D67).

    properties
        Root (1,1) string
    end

    methods (TestClassSetup)
        function closeOpenProject(testCase)
            % Only one project can be open: close the caller's and reopen it afterwards (as in projectTest).
            % openProject changes the current folder: put it back, or the later tests of the same run lose theirs.
            testCase.addTeardown(@cd, pwd);
            open = matlab.project.rootProject;
            if ~isempty(open)
                previous = open.RootFolder;
                testCase.addTeardown(@() openProject(previous));
                close(open);
            end
        end
    end

    methods (TestMethodSetup)
        function openACopy(testCase)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.Root = string(fixture.Folder);
            repo = string(fileparts(fileparts(mfilename("fullpath"))));
            [status, out] = system(sprintf('git -C "%s" ls-files', repo));
            testCase.assertEqual(status, 0, out);
            for file = reshape(splitlines(strip(string(out))), 1, [])
                target = fullfile(testCase.Root, file);
                if ~isfolder(fileparts(target)), mkdir(fileparts(target)); end
                copyfile(fullfile(repo, file), target);
            end
            testCase.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(testCase.Root));
            testCase.addTeardown(@() buildPlanTest.closeProject());
            openProject(testCase.Root);
        end
    end

    methods (Test)
        function buildfileListsTheTasks(testCase)
            plan = matlab.buildtool.Plan.load(fullfile(testCase.Root, "buildfile.m"));
            testCase.verifyEqual(sort([plan.Tasks.Name]), ["advisor", "coverage", "dictionary", "model", "pool", "test"]);
            % What the model build reads besides its script: the schedule, the variant tools, the Dashboard panel and the
            % level enumerations.
            inputs = replace(string(plan("model").Inputs.absolutePaths()), testCase.Root + filesep, "");
            parts = struct2cell(variant_sets().x500_L0);
            levels = "src/+" + replace(string(cellfun(@class, parts, "UniformOutput", false)), ".", "/") + ".m";
            read = ["src/+models/firstFlightSchedule.m"; "tools/variant_sets.m"; "tools/variant_selector.m"; ...
                "tools/variant_subsystem.m"; "tools/dashboard_panel.m"; levels(:)];
            testCase.verifyEmpty(setdiff(read, inputs));
            testCase.verifyFalse(ismember("src/+ctrl/rateControl.m", inputs));
        end

        function dictionaryIsSkippedOnlyWhenNothingChanged(testCase)
            testCase.verifyRuns("dictionary", "first run");
            testCase.verifySkips("dictionary", "nothing changed");
            writelines("% touched", fullfile(testCase.Root, "config", "vehicle", "motor_params.m"), "WriteMode", "append");
            testCase.verifyRuns("dictionary", "config changed");
            testCase.verifySkips("dictionary", "nothing changed since");
            Simulink.data.dictionary.closeAll("model_data.sldd", "-discard");
            delete(fullfile(testCase.Root, "model_data.sldd"));
            testCase.verifyRuns("dictionary", "output gone");
            testCase.verifyTrue(isfile(fullfile(testCase.Root, "model_data.sldd")));
        end

        function failedTaskReportsAndRunsAgain(testCase)
            file = fullfile(testCase.Root, "config", "noisy.m");
            writelines(["function s = noisy()"; "warning('x:y', 'noisy config'); s = struct('noisy_value', 1);"; "end"], file);
            for k = 1:2   % a failure is never remembered as done
                failure = run_build_task(testCase.Root, "dictionary");
                testCase.verifySubstring(failure, "build_dictionary warned: noisy config");
            end
        end

        function outdatedModelFailsTheGateAndModelTaskRepairsIt(testCase)
            file = fullfile(testCase.Root, "models", "uav_first_flight.slx");
            committed = buildPlanTest.bytes(file);
            gate = {"Write", false};
            testCase.verifyRuns("model", "first run", gate);
            testCase.verifyEqual(buildPlanTest.bytes(file), committed, "an up-to-date model is not rewritten");
            testCase.verifySkips("model", "nothing changed", gate);
            writelines("% touched", fullfile(testCase.Root, "src", "+ctrl", "rateControl.m"), "WriteMode", "append");
            testCase.verifySkips("model", "a change in src/ does not rebuild the model", gate);

            script = fullfile(testCase.Root, "tools", "build_first_flight_model.m");
            text = string(fileread(script));
            changed = replace(text, """SaveFormat"", ""Dataset""", """SaveFormat"", ""Array""");
            testCase.assertNotEqual(changed, text);
            writelines(changed, script);
            rehash
            failure = run_build_task(testCase.Root, "model", gate);
            testCase.verifySubstring(failure, "does not match tools/build_first_flight_model.m");
            testCase.verifyEqual(buildPlanTest.bytes(file), committed, "the gate writes no tracked file");

            load_system(file);
            set_param("uav_first_flight", "StopTime", "1");
            failure = run_build_task(testCase.Root, "model", gate);
            testCase.verifySubstring(failure, "unsaved changes");
            testCase.verifyTrue(bdIsLoaded("uav_first_flight"), "the user's edit is kept");
            close_system("uav_first_flight", 0);

            testCase.verifyRuns("model", "rebuild");
            testCase.verifyNotEqual(buildPlanTest.bytes(file), committed);
            testCase.verifyRuns("model", "matches again", gate);
        end
    end

    methods (Test)
        function testTaskFailsWithTheTests(testCase)
            tests = fullfile(testCase.Root, "tests");
            rmdir(tests, "s");
            mkdir(tests);
            lines = ["function tests = oneTest"; "tests = functiontests(localfunctions);"; "end"
                "function testOne(testCase)"; "verifyTrue(testCase, true);"; "end"];
            writelines(lines, fullfile(tests, "oneTest.m"));
            testCase.verifyEqual(run_build_task(testCase.Root, "test"), "");
            writelines(replace(lines, "true);", "false);"), fullfile(tests, "oneTest.m"));
            rehash
            testCase.verifySubstring(run_build_task(testCase.Root, "test"), "1 of 1 tests failed or incomplete");
            testCase.verifySubstring(run_build_task(testCase.Root, "test", {"Mode", "affected"}), "This is not the full check");
        end
    end

    methods
        function verifyRuns(testCase, task, why, varargin)
            [failure, upToDate] = run_build_task(testCase.Root, task, varargin{:});
            testCase.assertEqual(failure, "", why);
            testCase.verifyFalse(upToDate, why);
        end

        function verifySkips(testCase, task, why, varargin)
            [failure, upToDate] = run_build_task(testCase.Root, task, varargin{:});
            testCase.assertEqual(failure, "", why);
            testCase.verifyTrue(upToDate, why);
        end
    end

    methods (Static)
        function closeProject()
            if bdIsLoaded("uav_first_flight"), close_system("uav_first_flight", 0); end
            open = matlab.project.rootProject;
            if ~isempty(open), close(open); end
            Simulink.data.dictionary.closeAll("model_data.sldd", "-discard");
        end

        function data = bytes(file)
            id = fopen(file);
            data = fread(id, Inf, "*uint8");
            fclose(id);
        end
    end
end
