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

        function affectedCheckFailsOnAFailingTest(testCase)
            testCase.plant("src/+b/two.m", ["function y = two()"; "y = 3;"; "end"]);
            testCase.verifyError(@() runTestsTest.checkQuiet(testCase.Repo, "affected"), "check:failed");
        end

        function workersGiveTheSameResultsAsOneSession(testCase)
            % Packages, parameters, a failing and an incomplete test, and one file that runs alone after the pool closed.
            if ~canUseParallelPool()
                testCase.log(1, "no Parallel Computing Toolbox: serial only");
                return
            end
            testCase.plantTest("failTest", "verifyTrue(testCase, false);");
            testCase.plantTest("skipTest", "assumeFail(testCase);");
            testCase.plant("tests/+pkg/paramTest.m", ["classdef paramTest < matlab.unittest.TestCase"
                "properties (TestParameter), x = {1, 2}; end"
                "methods (Test), function positive(testCase, x), testCase.verifyGreaterThan(x, 0); end, end"
                "end"]);
            testCase.plantTest("projectTest", "verifyTrue(testCase, true);");   % a name in the Alone list
            serial = testCase.runQuiet("Workers", 1);
            before = Simulink.fileGenControl("getConfig");

            parallel = testCase.runQuiet("Workers", 2);

            testCase.verifyEqual(parallel.workers, 2);
            columns = ["name", "file", "failed"];
            testCase.verifyEqual(sortrows(parallel.tests(:, columns)), sortrows(serial.tests(:, columns)));
            testCase.verifyEqual([parallel.n_total, parallel.n_run, parallel.n_failed], [7 7 2]);
            testCase.verifyEmpty(parallel.problems);
            testCase.verifyEmpty(gcp("nocreate"), "the pool is closed again");
            testCase.verifyEqual(Simulink.fileGenControl("getConfig").CacheFolder, before.CacheFolder);
            testCase.verifyFalse(isfolder(fullfile(testCase.Repo, "slprj")));

            % A lost worker is now the only fault. Its death can take the pool and so other files with it.
            delete(fullfile(testCase.Repo, "tests", "failTest.m"));
            delete(fullfile(testCase.Repo, "tests", "skipTest.m"));
            testCase.plantTest("dyingTest", "feature('getpid'); system(sprintf('kill -9 %d', feature('getpid')));");
            testCase.git("add -A");
            [out, id] = runTestsTest.checkOutcome(testCase.Repo, "Workers", 2);
            testCase.verifyEqual(id, "check:failed", "a lost worker fails the gate");
            testCase.verifySubstring(out, "tests/dyingTest.m did not finish on its worker");
            testCase.verifySubstring(out, "of 6 selected tests gave a result");
            faults = regexp(out, "(?<=\n  - )[^\n]*", "match");
            testCase.verifyTrue(all(contains(faults, ["did not finish on its worker", "selected tests gave a result"])), out);
            testCase.verifyEmpty(gcp("nocreate"), "the pool is closed after a crash too");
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
            counts = arrayfun(@(gib) test_workers(40, gib, true), [0.5 3 5 8 14 100]);
            testCase.verifyTrue(issorted(counts));
            testCase.verifyEqual(counts([1 2]), [1 1], "too little memory: this session");
            testCase.verifyGreaterThan(counts(4), 1);
            testCase.verifyEqual(counts(6), 6, "capped");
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
        function [out, id] = checkOutcome(root, varargin) %#ok<INUSD>
            id = "";
            out = string(evalc("try, check(root, varargin{:}); catch err, id = string(err.identifier); end"));
        end

        function checkQuiet(root, mode)
            evalc("check(root, ""Mode"", mode)");
        end
    end
end
