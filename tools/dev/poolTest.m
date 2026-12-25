classdef poolTest < matlab.unittest.TestCase
    % tools/run_tests.m in two worker processes, on a throwaway repo (issue #100). Needs Parallel Computing Toolbox and
    % starts two pools, so it is outside check: "buildtool pool".

    properties
        Repo (1,1) string
    end

    methods (TestMethodSetup)
        function makeRepo(testCase)
            root = fileparts(fileparts(fileparts(mfilename("fullpath"))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "tools")));
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.Repo = string(fixture.Folder);
            mkdir(fullfile(testCase.Repo, "icd"));
            copyfile(fullfile(root, "icd", "icd_buses.m"), fullfile(testCase.Repo, "icd"));
            testCase.plant("src/+a/one.m", ["function y = one()"; "y = 1;"; "end"]);
            testCase.plantTest("aTest", "verifyEqual(testCase, a.one(), 1);");
            testCase.plantTest("bTest", "verifyEqual(testCase, a.one(), 1);");
            testCase.plantTest("projectTest", "verifyTrue(testCase, true);");   % a name in the Alone list
            testCase.plant("tests/+pkg/paramTest.m", ["classdef paramTest < matlab.unittest.TestCase"
                "properties (TestParameter), x = {1, 2}; end"
                "methods (Test), function positive(testCase, x), testCase.verifyGreaterThan(x, 0); end, end"
                "end"]);
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(testCase.Repo, "src")));
            testCase.git("init -q");
        end
    end

    methods (Test)
        function workersGiveTheSameResultsAsOneSession(testCase)
            testCase.plantTest("failTest", "verifyTrue(testCase, false);");
            testCase.plantTest("skipTest", "assumeFail(testCase);");
            serial = testCase.runQuiet(1);
            before = Simulink.fileGenControl("getConfig");

            parallel = testCase.runQuiet(2);

            testCase.verifyEqual(parallel.workers, 2);
            columns = ["name", "file", "failed"];
            testCase.verifyEqual(sortrows(parallel.tests(:, columns)), sortrows(serial.tests(:, columns)));
            testCase.verifyEqual([parallel.n_total, parallel.n_run, parallel.n_failed], [7 7 2]);
            testCase.verifyEmpty(parallel.problems);
            testCase.verifyEmpty(gcp("nocreate"), "the pool is closed again");
            testCase.verifyEqual(Simulink.fileGenControl("getConfig").CacheFolder, before.CacheFolder);
            testCase.verifyFalse(isfolder(fullfile(testCase.Repo, "slprj")));
        end

        function coderSkipComesBackFromTheWorkers(testCase)
            % Issue #111: a test skipped for want of a Coder licence is listed, not failed, also when it ran on a worker;
            % the worker takes UCR_NO_CODER from the client at this call.
            old = getenv("UCR_NO_CODER");
            testCase.addTeardown(@() setenv("UCR_NO_CODER", old));
            setenv("UCR_NO_CODER", "1");
            testCase.plantTest("coderTest", "[ok, why] = coder_license(""matlab""); assumeTrue(testCase, ok, why);");
            testCase.plantTest("otherTest", "assumeFail(testCase, ""something else"");");
            report = testCase.runQuiet(2);
            testCase.verifyEqual(report.workers, 2);
            testCase.verifyEqual(report.skipped.name, "coderTest/testOne");
            [~, prefix] = coder_license("prefix");
            testCase.verifyEqual(report.skipped.reason, prefix + "UCR_NO_CODER=1");
            testCase.verifyEqual(report.n_failed, 1, "only the other incomplete test fails");
            setenv("UCR_NO_CODER", "");
            report = testCase.runQuiet(2);
            testCase.verifyEqual(report.n_skipped, 0, "the next call sees the client's value again");
        end

        function lostWorkerFailsTheGate(testCase)
            % The lost worker is the only fault. Its death can take the pool and so other files with it.
            testCase.plantTest("dyingTest", "system(sprintf('kill -9 %d', feature('getpid')));");
            testCase.git("add -A");
            root = testCase.Repo; %#ok<NASGU>
            id = "";
            out = string(evalc("try, check(root, ""Workers"", 2); catch err, id = string(err.identifier); end"));
            testCase.verifyEqual(id, "check:failed");
            testCase.verifySubstring(out, "tests/dyingTest.m did not finish on its worker");
            testCase.verifySubstring(out, "of 6 selected tests gave a result");
            faults = regexp(out, "(?<=\n  - )[^\n]*", "match");
            testCase.verifyNotEmpty(faults);
            testCase.verifyTrue(all(contains(faults, ["did not finish on its worker", "selected tests gave a result"])), out);
            testCase.verifyEmpty(gcp("nocreate"), "the pool is closed after a crash too");
        end
    end

    methods
        function report = runQuiet(testCase, workers) %#ok<INUSD,STOUT>
            evalc("report = run_tests(testCase.Repo, ""Workers"", workers);");
        end

        function plantTest(testCase, name, body)
            testCase.plant("tests/" + name + ".m", ["function tests = " + name; "tests = functiontests(localfunctions);"; "end"
                "function testOne(testCase)"; body; "end"]);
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
end
