classdef checkGateTest < matlab.unittest.TestCase
    %CHECKGATETEST Run tools/check.m on a throwaway git repo and prove each gate can fail.
    %   Every violation test plants ONE problem on a fixture that otherwise passes, and asserts
    %   both the problem count and the message of the step that must catch it.

    properties
        Repo (1,1) string
    end

    properties (TestParameter)
        leakFile = struct( ...
            "estimator", "src/+estimator/leak.m", ...
            "newPackage", "src/+nav/leak.m", ...
            "topLevel", "src/leak.m", ...
            "nestedAllowedName", "src/+ctrl/+sensors/leak.m");
        forbiddenFile = struct( ...
            "asv", "notes.asv", ...
            "matAtRoot", "run.mat", ...
            "matBelowBaselines", "tests/baselines/sub/bad.mat", ...
            "matInNestedBaselines", "data/tests/baselines/bad.mat", ...
            "codegen", "codegen/a.c", ...
            "mex", "src/f.mexa64");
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
            for p = ["+plant", "+env", "+sensors", "+logger"]
                testCase.plant("src/" + p + "/usesTruth.m", truthUser("usesTruth"));
            end
            testCase.git("init -q");
        end
    end

    methods (Test)
        function cleanRepoPasses(testCase)
            testCase.verifySubstring(testCase.runGate(), "CHECK PASSED");
        end

        function truthLeakFails(testCase, leakFile)
            testCase.plant(leakFile, truthUser("leak"));
            testCase.verifyOneProblem("truth leak: leak.m");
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

        function failingTestFails(testCase)
            testCase.plant("tests/brokenTest.m", [ ...
                "function tests = brokenTest"
                "tests = functiontests(localfunctions);"
                "end"
                "function testFails(testCase)"
                "verifyTrue(testCase, false);"
                "end"]);
            testCase.verifyOneProblem("1 of 2 tests failed or incomplete");
        end
    end

    methods
        function verifyOneProblem(testCase, message)
            out = testCase.runGate();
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

        function out = runGate(testCase)
            testCase.git("add -A -f");
            out = string(evalc("gateResult(testCase.Repo)"));
        end
    end
end

function gateResult(root)
    try
        check(root);
    catch err
        disp(err.message);
    end
end

function lines = truthUser(name)
    lines = ["function " + name; "% reads VehicleTruth"; "end"];
end
