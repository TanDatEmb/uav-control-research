classdef quickSetTest < matlab.unittest.TestCase
    % tools/quick_tests.m and the quick mode of tools/run_tests.m and check (issue #352).

    properties
        Root (1,1) string
    end

    methods (TestClassSetup)
        function addTools(testCase)
            testCase.Root = string(fileparts(fileparts(mfilename("fullpath"))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(testCase.Root, "tools")));
        end
    end

    methods (Test)
        function everyModuleOfSrcHasATestInTheQuickSet(testCase)
            entries = dir(fullfile(testCase.Root, "src", "+*"));
            modules = extractAfter(string({entries([entries.isdir]).name}), "+");
            testCase.assertNotEmpty(modules);
            quick = quick_tests();
            testCase.verifyEmpty(setdiff(modules, quick.module), "module of src/ without a quick test");
            testCase.verifyEmpty(setdiff(quick.module, modules), "quick row names a module that src/ does not have");
        end

        function everyQuickFileExistsOnceAndNamesItsModule(testCase)
            quick = quick_tests();
            testCase.verifyEqual(numel(unique(quick.file)), height(quick), "a file is listed twice");
            for k = 1:height(quick)
                path = fullfile(testCase.Root, quick.file(k));
                testCase.assertTrue(isfile(path), quick.file(k) + " does not exist");
                text = string(fileread(path));
                testCase.verifyTrue(contains(text, quick.module(k) + "."), ...
                    quick.file(k) + " does not name " + quick.module(k) + ".");
            end
        end

        function quickSetHoldsNoSlowKindOfTest(testCase)
            % A test that generates code, builds or runs the model belongs to the full check only.
            quick = quick_tests();
            testCase.verifyFalse(any(contains(quick.file, ["Codegen", "modelBuild", "Equivalence", "Variant", "firstFlight"])));
        end

        function quickModeRunsOnlyTheQuickSet(testCase)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            repo = string(fixture.Folder);
            mkdir(fullfile(repo, "tests"));
            for name = ["aTest", "bTest"]
                lines = ["classdef " + name + " < matlab.unittest.TestCase"; "    methods (Test)"; ...
                    "        function testOne(testCase)"; "            testCase.verifyTrue(true);"; ...
                    "        end"; "    end"; "end"];
                writelines(lines, fullfile(repo, "tests", name + ".m"));
            end
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(repo, "tests")));
            timesFile = fullfile(repo, "out", "times.csv");
            evalc("report = run_tests(repo, ""Mode"", ""quick"", ""QuickSet"", ""tests/bTest.m"", ""TimesFile"", timesFile);");
            testCase.verifyEqual(report.tests.name, "bTest/testOne");
            testCase.verifyEqual([report.n_total, report.n_run, report.n_failed], [2 1 0]);
            written = readtable(timesFile, "TextType", "string");
            testCase.verifyEqual(string(written.Properties.VariableNames), ["name", "file", "duration_s", "failed", "skipped"]);
            testCase.verifyEqual(written.file, "tests/bTest.m");
        end

        function timesFileListsEveryTestSlowestFirst(testCase)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            repo = string(fixture.Folder);
            mkdir(fullfile(repo, "tests"));
            lines = ["classdef slowFastTest < matlab.unittest.TestCase"; "    methods (Test)"; ...
                "        function fast(testCase)"; "            testCase.verifyTrue(true);"; "        end"; ...
                "        function slow(testCase)"; "            pause(0.3);"; "            testCase.verifyTrue(true);"; ...
                "        end"; "    end"; "end"];
            writelines(lines, fullfile(repo, "tests", "slowFastTest.m"));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(repo, "tests")));
            timesFile = fullfile(repo, "times.csv");
            evalc("run_tests(repo, ""TimesFile"", timesFile);");
            written = readtable(timesFile, "TextType", "string");
            testCase.verifyEqual(written.name, ["slowFastTest/slow"; "slowFastTest/fast"]);
            testCase.verifyTrue(issorted(written.duration_s, "descend"));
        end
    end
end
