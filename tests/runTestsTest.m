classdef runTestsTest < matlab.unittest.TestCase
    % tools/run_tests.m, tools/test_workers.m and the affected mode of check on a throwaway repo (issue #100).

    properties
        Repo (1,1) string
    end

    methods (TestClassSetup)
        function addTools(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "tools")));
        end
    end

    methods (TestMethodSetup)
        function makeRepo(testCase)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.Repo = string(fixture.Folder);
            root = fileparts(fileparts(mfilename("fullpath")));
            mkdir(fullfile(testCase.Repo, "icd"));
            copyfile(fullfile(root, "icd", "icd_buses.m"), fullfile(testCase.Repo, "icd"));
            testCase.plant("src/+a/one.m", ["function y = one()"; "y = 1;"; "end"]);
            testCase.plant("src/+b/two.m", ["function y = two()"; "y = 2;"; "end"]);
            testCase.plantTest("aTest", "verifyEqual(testCase, a.one(), 1);");
            testCase.plantTest("bTest", "verifyEqual(testCase, b.two(), 2);");
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(testCase.Repo, "src")));
            testCase.git("init -q");
            testCase.git("add -A");
            testCase.git("-c user.name=test -c user.email=test@example.invalid commit -qm start");
            testCase.git("update-ref refs/remotes/origin/main HEAD");
        end
    end

    methods (Test)
        function fullModeRunsEveryTest(testCase)
            report = testCase.runQuiet();
            testCase.verifyEqual(sort(report.tests.name), ["aTest/testOne"; "bTest/testOne"]);
            testCase.verifyEqual(sort(report.tests.file), ["tests/aTest.m"; "tests/bTest.m"]);
            testCase.verifyEqual([report.n_total, report.n_run, report.n_failed, report.workers], [2 2 0 1]);
            testCase.verifyEmpty(report.problems);
        end

        function affectedModeRunsTheAffectedTests(testCase)
            testCase.plant("src/+b/two.m", ["function y = two()"; "y = 3;"; "end"]);   % breaks bTest
            report = testCase.runQuiet("Mode", "affected");
            testCase.verifyEqual(report.tests.name, "bTest/testOne");
            testCase.verifyEqual([report.n_total, report.n_run, report.n_failed], [2 1 1]);
        end

        function affectedModeWithoutABaseRunsEverything(testCase)
            testCase.git("update-ref -d refs/remotes/origin/main");
            report = testCase.runQuiet("Mode", "affected");
            testCase.verifyTrue(report.selection.all);
            testCase.verifyEqual(report.n_run, 2);
        end

        function affectedCheckIsNotTheGate(testCase)
            testCase.plant("src/+b/two.m", ["function y = two()"; "y = 2 + 0;"; "end"]);
            out = string(evalc("check(testCase.Repo, ""Mode"", ""affected"")"));
            testCase.verifySubstring(out, "affected mode: 1 of 2 tests");
            testCase.verifySubstring(out, "This is not the full check");
            testCase.verifyFalse(contains(out, "CHECK PASSED"));
        end

        function quickCheckIsNotTheGate(testCase)
            testCase.plant(".gitignore", "results/");
            out = string(evalc("check(testCase.Repo, ""Mode"", ""quick"", ""QuickSet"", ""tests/aTest.m"")"));
            testCase.verifySubstring(out, "quick mode: 1 of 2 tests (custom QuickSet)");
            testCase.verifySubstring(out, "QUICK TESTS OK. This is not the full check");
            testCase.verifyFalse(contains(out, "CHECK PASSED"));
            times = readtable(fullfile(testCase.Repo, "results", "test_times_quick.csv"), "TextType", "string");
            testCase.verifyEqual(times.name, "aTest/testOne");
            testCase.verifyFalse(isfile(fullfile(testCase.Repo, "results", "test_times.csv")));   % a full run's table stays
        end

        function noTimesFileWhereGitDoesNotIgnoreIt(testCase)
            evalc("check(testCase.Repo, ""Mode"", ""quick"", ""QuickSet"", ""tests/aTest.m"")");
            testCase.verifyFalse(isfolder(fullfile(testCase.Repo, "results")));
        end

        function quickSetNamingAMissingFileIsAnError(testCase)
            testCase.verifyError(@() run_tests(testCase.Repo, "Mode", "quick", "QuickSet", "tests/noSuchTest.m"), ...
                "run_tests:quickMissing");
        end

        function affectedCheckFailsOnAFailingTest(testCase)
            testCase.plant("src/+b/two.m", ["function y = two()"; "y = 3;"; "end"]);
            testCase.verifyError(@() runTestsTest.checkQuiet(testCase.Repo, "affected"), "check:failed");
        end

        function modelRebuildTestRunsFirstInASession(testCase)
            % Issue #389: modelRebuildTest counts build files and needs a session that ran no model test before it.
            order = fullfile(testCase.Repo, "order.txt");
            setenv("UCR_ORDER_FILE", order);
            testCase.addTeardown(@() setenv("UCR_ORDER_FILE", ""));
            for name = ["aTest", "bTest", "modelRebuildTest"]
                testCase.plantTest(name, "writelines(""" + name + """, getenv(""UCR_ORDER_FILE""), WriteMode=""append"");");
            end
            testCase.git("add -A");

            report = testCase.runQuiet("Workers", 1);

            testCase.verifyEqual(splitlines(strip(string(fileread(order)))), ["modelRebuildTest"; "aTest"; "bTest"], "it ran first, the others in their order");
            testCase.verifyEqual(sort(report.tests.name), ["aTest/testOne"; "bTest/testOne"; "modelRebuildTest/testOne"], "its result is in the report");
            testCase.verifyEqual([report.n_total, report.n_run, report.n_failed], [3 3 0]);
            testCase.verifyEmpty(report.problems);
        end

        function mergeKeepsEveryResult(testCase)
            names = ["a/one"; "a/two"; "b/one"];
            files = ["tests/a.m"; "tests/a.m"; "tests/b.m"];
            [tests, problems] = merge_test_results(names, files, {runTestsTest.part("b/one", true), ...
                runTestsTest.part(["a/one"; "a/two"], [false; false])});
            testCase.verifyEmpty(problems);
            testCase.verifyEqual(tests.name, ["b/one"; "a/one"; "a/two"]);
            testCase.verifyEqual(tests.file, ["tests/b.m"; "tests/a.m"; "tests/a.m"]);
            testCase.verifyEqual(tests.failed, [true; false; false]);
        end

        function mergeReportsMissingAndRepeatedTests(testCase)
            names = ["a/one"; "b/one"];
            files = ["tests/a.m"; "tests/b.m"];
            one = runTestsTest.part("a/one", false);
            [tests, problems] = merge_test_results(names, files, {one, "tests/b.m did not finish"});
            testCase.verifyEqual(problems, ["tests/b.m did not finish"; "1 of 2 selected tests gave a result"]);
            testCase.verifyEqual(tests.name, "a/one");
            [~, problems] = merge_test_results(names, files, {one, one});   % right number, wrong tests
            testCase.verifyNumElements(problems, 1);
            [tests, problems] = merge_test_results(names, files, {"lost", "lost"});
            testCase.verifyEqual(problems(end), "0 of 2 selected tests gave a result");
            testCase.verifyEmpty(tests);
        end

        function relativeRootNamesTheSameFiles(testCase)
            testCase.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(testCase.Repo));
            evalc("report = run_tests(""."");");
            testCase.verifyEqual(sort(report.tests.file), ["tests/aTest.m"; "tests/bTest.m"]);
        end

        function badWorkerCountIsRejected(testCase)
            for bad = [0 -1 2.5 Inf]
                testCase.verifyError(@() run_tests(testCase.Repo, "Workers", bad), "run_tests:workers");
            end
        end

        function memorySetsTheWorkerCount(testCase)
            testCase.unsetWorkers();
            counts = arrayfun(@(gib) test_workers(40, gib, true), [0.5 3 8 12 100]);
            testCase.verifyTrue(issorted(counts));
            testCase.verifyEqual(counts(1:3), [1 1 1], "too little memory: this session");
            testCase.verifyGreaterThan(counts(4), 1);
            testCase.verifyEqual(counts(5), 6, "capped");
        end

        function noPoolForASmallSuiteOrWithoutTheToolbox(testCase)
            testCase.unsetWorkers();
            testCase.verifyEqual(test_workers(7, 100, true), 1);
            testCase.verifyEqual(test_workers(40, 100, false), 1);
        end

        function environmentVariableSetsTheCount(testCase)
            testCase.unsetWorkers();
            setenv("UCR_TEST_WORKERS", "3");
            testCase.verifyEqual(test_workers(40, 0.5, true), 3);
            testCase.verifyEqual(test_workers(40, 100, false), 1, "never without the toolbox");
            for bad = ["0", "2.5", "many"]
                setenv("UCR_TEST_WORKERS", bad);
                testCase.verifyError(@() test_workers(40, 100, true), "test_workers:count");
            end
        end
    end

    methods
        function report = runQuiet(testCase, varargin) %#ok<STOUT>
            evalc("report = run_tests(testCase.Repo, varargin{:});");
        end

        function unsetWorkers(testCase)
            old = getenv("UCR_TEST_WORKERS");
            testCase.addTeardown(@() setenv("UCR_TEST_WORKERS", old));
            setenv("UCR_TEST_WORKERS", "");
        end

        function plantTest(testCase, name, body)
            testCase.plant("tests/" + name + ".m", [ ...
                "function tests = " + name
                "tests = functiontests(localfunctions);"
                "end"
                "function testOne(testCase)"
                body
                "end"]);
        end

        function plant(testCase, file, lines)
            target = fullfile(testCase.Repo, file);
            if ~isfolder(fileparts(target)), mkdir(fileparts(target)); end
            writelines(lines, target);
        end

        function git(testCase, args)
            [status, out] = system(sprintf('git -C "%s" %s', testCase.Repo, args));
            testCase.assertEqual(status, 0, out);
        end
    end

    methods (Static)
        function part = part(names, failed)
            part = table(names, failed, zeros(numel(names), 1), 'VariableNames', {'name', 'failed', 'duration_s'});
        end

        function checkQuiet(root, mode)
            evalc("check(root, ""Mode"", mode)");
        end
    end
end
