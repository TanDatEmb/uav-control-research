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
                code = string(regexprep(char(text), '%[^\n]*', ""));   % no comments
                testCase.verifyTrue(~isempty(regexp(code, "(?<![\w.])" + quick.module(k) + "\.[A-Za-z]", "once")), ...
                    quick.file(k) + " does not call " + quick.module(k) + ".");
                testCase.verifyNotEmpty(matlab.unittest.TestSuite.fromFile(char(path)), quick.file(k) + " holds no test");
            end
        end

        function quickSetHoldsNoSlowKindOfTest(testCase)
            % A test that generates code, builds or runs the model belongs to the full check only.
            quick = quick_tests();
            testCase.verifyFalse(any(contains(quick.file, ["Codegen", "modelBuild", "Equivalence", "Variant", "firstFlight"], ...
                "IgnoreCase", true)));
            for file = reshape(quick.file, 1, [])
                code = regexprep(fileread(fullfile(testCase.Root, file)), '%[^\n]*', "");
                testCase.verifyEmpty(regexp(code, '\b(sim|slbuild|codegen|load_system|open_system)\s*\(', "match"), ...
                    file + " calls a Simulink or codegen function");
            end
        end

        function quickModeRunsOnlyTheQuickSet(testCase)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            repo = string(fixture.Folder);
            mkdir(fullfile(repo, "tests"));
            for name = ["quickATest", "quickBTest"]
                lines = ["classdef " + name + " < matlab.unittest.TestCase"; "    methods (Test)"; ...
                    "        function testOne(testCase)"; "            testCase.verifyTrue(true);"; ...
                    "        end"; "    end"; "end"];
                writelines(lines, fullfile(repo, "tests", name + ".m"));
            end
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(repo, "tests")));
            timesFile = fullfile(repo, "out", "times.csv");
            evalc("report = run_tests(repo, ""Mode"", ""quick"", ""QuickSet"", ""tests/quickBTest.m"", ""TimesFile"", timesFile);");
            testCase.verifyEqual(report.tests.name, "quickBTest/testOne");
            testCase.verifyEqual([report.n_total, report.n_run, report.n_failed], [2 1 0]);
            written = readtable(timesFile, "TextType", "string");
            testCase.verifyEqual(string(written.Properties.VariableNames), ["name", "file", "duration_s", "failed", "skipped"]);
            testCase.verifyEqual(written.file, "tests/quickBTest.m");
        end

        function timesFileListsEveryTestSlowestFirst(testCase)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            repo = string(fixture.Folder);
            mkdir(fullfile(repo, "tests"));
            lines = ["classdef slowFastTest < matlab.unittest.TestCase"; "    methods (Test)"; ...
                "        function slow(testCase)"; "            pause(0.3);"; "            testCase.verifyTrue(true);"; ...
                "        end"; ...
                "        function fast(testCase)"; "            testCase.verifyTrue(true);"; "        end"; ...
                "    end"; "end"];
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
