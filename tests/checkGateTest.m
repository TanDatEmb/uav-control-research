classdef checkGateTest < matlab.unittest.TestCase
    %CHECKGATETEST Run tools/check.m on a throwaway git repo and prove each gate can fail.
    %   Every violation test plants ONE problem on a fixture that otherwise passes, and asserts
    %   both the problem count and the message of the step that must catch it.

    properties
        Repo (1,1) string
    end

    properties (TestParameter)
        leakFile = struct( ...
            "env", "src/+env/leak.m", ...
            "sensors", "src/+sensors/leak.m", ...
            "logger", "src/+logger/leak.m", ...
            "newPackage", "src/+nav/leak.m", ...
            "topLevel", "src/top_leak.m", ...
            "nestedAllowedName", "src/+ctrl/+estimator/leak.m", ...
            "estimatorOtherFile", "src/+estimator/otherEstimator.m", ...
            "estimatorNested", "src/+estimator/+ekf/leak.m", ...
            "truthToEstimateElsewhere", "src/+ctrl/truthToEstimate.m");
        % The scan reports the pattern it matched; the used text is a topic or bus name that contains it.
        truthToken = struct( ...
            "groundtruthTopic", "vehicle_attitude_groundtruth|_groundtruth", ...
            "plantStateTopic", "plant_state|plant_state", ...
            "plantStateBus", "PlantState|PlantState");
        forbiddenFile = struct( ...
            "asv", "notes.asv", ...
            "matAtRoot", "run.mat", ...
            "matBelowBaselines", "tests/baselines/sub/bad.mat", ...
            "matInNestedBaselines", "data/tests/baselines/bad.mat", ...
            "codegen", "codegen/a.c", ...
            "mex", "src/f.mexa64", ...
            "mexCompanion", "src/f.mexw64.pdb", ...
            "upperCase", "RUN.MAT", ...
            "nonAscii", "báo.mat");
        unfinishedTest = struct( ...
            "failed", "verifyTrue(testCase, false);", ...
            "incomplete", "assumeFail(testCase);");
        otherReason = struct( ...
            "noText", "assumeFail(testCase, ""something else"");", ...
            "containsPrefixInside", "assumeFail(testCase, ""not a no Coder licence: skip"");", ...
            "barePrefix", "assumeFail(testCase, ""no Coder licence: "");");
    end

    methods (TestClassSetup)
        function addTools(testCase)
            tools = fullfile(fileparts(fileparts(mfilename("fullpath"))), "tools");
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(tools));
        end
    end

    methods (TestMethodSetup)
        function makeCleanRepo(testCase)
            tmp = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.Repo = string(tmp.Folder);
            here = fileparts(fileparts(mfilename("fullpath")));
            mkdir(fullfile(testCase.Repo, "icd"));
            copyfile(fullfile(here, "icd", "icd_buses.m"), fullfile(testCase.Repo, "icd"));
            testCase.plant("tests/dummyTest.m", [ ...
                "function tests = dummyTest"
                "tests = functiontests(localfunctions);"
                "end"
                "function testPasses(testCase)"
                "verifyTrue(testCase, true);"
                "end"]);
            % Allowed exceptions: these must never be reported.
            testCase.plant("tests/baselines/ok.mat", "x");
            testCase.plant("src/codegen_ok.m", "function codegen_ok, end");
            testCase.plant("src/mex_ok.m", "function mex_ok, end");
            for p = ["+plant", "+eval"]
                testCase.plant("src/" + p + "/usesTruth.m", truthUser("usesTruth"));
            end
            testCase.plant("src/+eval/+metrics/usesTruth.m", truthUser("usesTruth"));
            testCase.plant("src/+estimator/truthToEstimate.m", truthUser("truthToEstimate"));
            testCase.plant("src/+sensors/readsEstimate.m", truthUser("readsEstimate", "vehicle_local_position"));
            testCase.git("init -q");
        end
    end

    methods (Test)
        function cleanRepoPasses(testCase)
            testCase.git("add -A -f");
            out = evalc("check(testCase.Repo)");   % no try/catch: any error fails the test
            testCase.verifySubstring(out, "CHECK PASSED");
        end

        function truthLeakFails(testCase, leakFile)
            testCase.plant(leakFile, truthUser("leak"));
            testCase.verifyOneProblem("truth leak: " + leakFile + " ");
        end

        function everyTruthTokenIsCaught(testCase, truthToken)
            parts = split(truthToken, "|");   % {text the file contains, pattern the scan reports}
            testCase.plant("src/+ctrl/leak.m", truthUser("leak", parts(1)));
            testCase.verifyOneProblem("truth leak: src/+ctrl/leak.m references " + parts(2));
        end

        function forbiddenFileFails(testCase, forbiddenFile)
            testCase.plant(forbiddenFile, "x");
            testCase.verifyOneProblem("forbidden tracked file: " + forbiddenFile);
        end

        function hugeBaselineFails(testCase)
            testCase.plant("tests/baselines/huge.mat", string(repmat('x', 1, 6e6)));
            testCase.verifyOneProblem("file > 5 MB: tests/baselines/huge.mat");
        end

        function missingTestsFolderFails(testCase)
            rmdir(fullfile(testCase.Repo, "tests"), "s");
            testCase.verifyOneProblem("no tests found");
        end

        function testsFolderWithoutTestsFails(testCase)
            delete(fullfile(testCase.Repo, "tests", "dummyTest.m"));
            testCase.verifyOneProblem("no tests found");
        end

        function unfinishedTestFails(testCase, unfinishedTest)
            testCase.plant("tests/brokenTest.m", [ ...
                "function tests = brokenTest"
                "tests = functiontests(localfunctions);"
                "end"
                "function testFails(testCase)"
                unfinishedTest
                "end"]);
            testCase.verifyOneProblem("1 of 2 tests failed or incomplete");
        end

        function codersSkipIsListedNotFailed(testCase)
            % Issue #111 criterion 2: with the licence query forced to false, the test is skipped with its reason,
            % check passes and says so.
            testCase.noCoder();
            testCase.plantAssuming("coderTest", "[ok, why] = coder_license(""matlab""); assumeTrue(testCase, ok, why);");
            testCase.git("add -A -f");
            [out, errId] = testCase.runStaged();
            testCase.verifyEqual(errId, "");
            testCase.verifySubstring(out, "CHECK PASSED");
            [~, prefix] = coder_license("prefix");
            testCase.verifySubstring(out, "skipped: 1 tests");
            testCase.verifySubstring(out, "coderTest/testAssumes: " + prefix + "UCR_NO_CODER=1");
            testCase.verifySubstring(out, "coderTest/testAssumes");
        end

        function otherAssumptionStillFailsWithoutCoder(testCase, otherReason)
            % Criterion 3: only the text of coder_license skips; another reason, or one that merely contains the text, fails.
            testCase.noCoder();
            testCase.plantAssuming("otherTest", otherReason);
            testCase.verifyOneProblem("1 of 2 tests failed or incomplete");
        end

        function failedTestStillFailsWithoutCoder(testCase)
            % Criterion 4, as far as a laptop without the licence can show it: skipping touches no failed test.
            testCase.noCoder();
            testCase.plantAssuming("failingTest", "verifyTrue(testCase, false);");
            testCase.verifyOneProblem("1 of 2 tests failed or incomplete");
        end

        function failureBeforeACoderSkipStillFails(testCase)
            % A test that fails and is then filtered by the licence assumption is failed and incomplete: failed wins.
            testCase.noCoder();
            testCase.plantAssuming("bothTest", [ ...
                "verifyTrue(testCase, false);"
                "[ok, why] = coder_license(""matlab""); assumeTrue(testCase, ok, why);"]);
            testCase.verifyOneProblem("1 of 2 tests failed or incomplete");
        end

        function aLicensedQueryGivesNoReason(testCase)
            old = getenv("UCR_NO_CODER");
            setenv("UCR_NO_CODER", "");
            testCase.addTeardown(@() setenv("UCR_NO_CODER", old));
            [ok, reason] = coder_license("matlab");
            testCase.assumeTrue(ok, "MATLAB Coder is not licensed here");
            testCase.verifyEqual(reason, "");
        end

        function noSkipLineWhenNothingIsSkipped(testCase)
            testCase.git("add -A -f");
            out = evalc("check(testCase.Repo)");
            testCase.verifyFalse(contains(out, "skipped:"));
        end

        function skippedTestsAreInTheReport(testCase)
            testCase.noCoder();
            testCase.plantAssuming("coderTest", "[ok, why] = coder_license(""simulink""); assumeTrue(testCase, ok, why);");
            testCase.git("add -A -f");
            report = run_tests(testCase.Repo, "Workers", 1);
            testCase.verifyEqual(report.n_skipped, 1);
            testCase.verifyEqual(report.n_failed, 0);
            [~, prefix] = coder_license("prefix");
            testCase.verifyEqual(report.skipped.reason, prefix + "UCR_NO_CODER=1");
        end

        function untrackedTestsFail(testCase)
            testCase.git("add -A -f");
            testCase.git("rm -q --cached tests/dummyTest.m");
            [out, errId] = testCase.runStaged();
            testCase.verifyEqual(errId, "check:failed");
            testCase.verifySubstring(out, "CHECK FAILED (1):");
            testCase.verifySubstring(out, "no git-tracked test file under tests/");
        end

        function forgottenNewTestFails(testCase)
            testCase.git("add -A -f");
            testCase.plant("tests/newTest.m", [ ...
                "function tests = newTest"
                "tests = functiontests(localfunctions);"
                "end"
                "function testPasses(testCase)"
                "verifyTrue(testCase, true);"
                "end"]);
            [out, errId] = testCase.runStaged();
            testCase.verifyEqual(errId, "check:failed");
            testCase.verifySubstring(out, "CHECK FAILED (1):");
            testCase.verifySubstring(out, "untracked file under tests/: tests/newTest.m");
        end

        function singleTrackedFileDoesNotCrash(testCase)
            testCase.git("add -f icd/icd_buses.m");
            [out, errId] = testCase.runStaged();
            testCase.verifyEqual(errId, "check:failed");
            testCase.verifySubstring(out, "[5/5] tests");
        end

        function missingIcdFails(testCase)
            delete(fullfile(testCase.Repo, "icd", "icd_buses.m"));
            testCase.verifyOneProblem("icd/icd_buses.m is missing");
        end
    end

    methods
        function noCoder(testCase)
            old = getenv("UCR_NO_CODER");
            setenv("UCR_NO_CODER", "1");
            testCase.addTeardown(@() setenv("UCR_NO_CODER", old));
        end

        function plantAssuming(testCase, name, body)
            testCase.plant("tests/" + name + ".m", [ ...
                "function tests = " + name
                "tests = functiontests(localfunctions);"
                "end"
                "function testAssumes(testCase)"
                body
                "end"]);
        end

        function verifyOneProblem(testCase, message)
            testCase.git("add -A -f");
            [out, errId] = testCase.runStaged();
            testCase.verifyEqual(errId, "check:failed");   % non-zero exit under matlab -batch
            testCase.verifySubstring(out, "CHECK FAILED (1):");
            testCase.verifySubstring(out, message);
        end

        function plant(testCase, relPath, lines)
            file = fullfile(testCase.Repo, relPath);
            if ~isfolder(fileparts(file)), mkdir(fileparts(file)); end
            writelines(lines, file);
        end

        function git(testCase, args)
            [st, out] = system(sprintf('git -C "%s" %s', testCase.Repo, args));
            testCase.assertEqual(st, 0, out);
        end

        function [out, errId] = runStaged(testCase)
            errId = "";
            out = string(evalc("errId = gateResult(testCase.Repo);"));
        end
    end
end

function errId = gateResult(root)
    errId = "";
    try
        check(root);
    catch err
        errId = string(err.identifier);
    end
end

function lines = truthUser(name, token)
    if nargin < 2
        token = "vehicle_local_position_groundtruth";
    end
    lines = ["function " + name; "% reads " + token; "end"];
end
