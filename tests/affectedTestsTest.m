classdef affectedTestsTest < matlab.unittest.TestCase
    % tools/affected_tests.m on a throwaway git repo (one rule per test) and on a copy of this repo (issue #100).

    properties
        Repo (1,1) string
    end

    properties (TestParameter)
        % changed file | test files that must run. wholeTest reads the whole repo, so it runs on every change.
        change = struct( ...
            "packageFunction", "src/+ctrl/rate.m|directTest,indirectTest,modelTest,wholeTest", ...
            "privateFunction", "src/+ctrl/private/clip.m|directTest,indirectTest,modelTest,wholeTest", ...
            "samePackageBareName", "src/+ctrl/gain.m|directTest,indirectTest,modelTest,wholeTest", ...
            "samePrivateNameElsewhere", "src/+nav/private/clip.m|importTest,navTest,wholeTest", ...
            "importedPackage", "src/+geo/turn.m|importTest,wholeTest", ...
            "plainWordCalled", "tools/audit.m|auditTest,wholeTest", ...
            "model", "models/demo_model.slx|modelTest,wholeTest", ...
            "buildScript", "tools/build_demo_model.m|modelTest,wholeTest", ...
            "scannedFolder", "config/sub/new_params.m|scanTest,wholeTest", ...
            "flatScan", "icd/new_buses.m|flatTest,wholeTest", ...
            "namedData", "tests/fixtures/golden.json|dataTest,wholeTest", ...
            "testItself", "tests/navTest.m|navTest,wholeTest", ...
            "newTest", "tests/brandNewTest.m|brandNewTest,wholeTest", ...
            "docs", "docs/note.md|wholeTest");
        unmapped = struct("project", "demo.prj", "startup", "startup.m", "gate", "tools/check.m", "gateHelper", "tools/test_workers.m", ...
            "classFolder", "src/+ctrl/@Filter/step.m", "ignore", ".gitignore", ...
            "resources", "resources/a.xml", "unnamedData", "tests/fixtures/orphan.json");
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
            testCase.plant("src/+ctrl/rate.m", "y = clip(gain(1));");
            testCase.plant("src/+ctrl/gain.m", "y = 1;");
            testCase.plant("src/+ctrl/private/clip.m", "y = 1;");
            testCase.plant("src/+nav/route.m", "y = clip(1);   % audit, not ctrl");
            testCase.plant("src/+nav/private/clip.m", "y = 2;");
            testCase.plant("src/+geo/turn.m", "y = 1;");
            testCase.plant("tools/run_demo.m", "sim('demo_model.slx');");
            testCase.plant("tools/build_demo_model.m", ["name = 'demo_model';"; "script = 'y = ctrl.rate(u);';"]);
            testCase.plant("tools/audit.m", "y = 1;");
            testCase.plant("tools/loop_demo.m", "y = ctrl.rate(1);");
            testCase.plant("models/demo_model.slx", "binary");
            testCase.plant("config/base_params.m", "y = 1;");
            testCase.plant("tests/fixtures/golden.json", "{}");
            testCase.plant("docs/note.md", "note");
            testCase.plant("tests/directTest.m", "ctrl.rate(1);");
            testCase.plant("tests/indirectTest.m", ["% geo.turn and nav.route in a comment do not count"; "loop_demo();"]);
            testCase.plant("tests/modelTest.m", "run_demo();");
            testCase.plant("tests/navTest.m", "nav.route();   % the audit word alone is not a call");
            testCase.plant("tests/importTest.m", ["import nav.route geo.*"; "turn(1);"]);
            testCase.plant("tests/auditTest.m", "evalc('audit(1)');");
            testCase.plant("tests/scanTest.m", "files = dir(fullfile(root, ""config"", ""**"", ""*.m""));");
            testCase.plant("tests/flatTest.m", "files = dir(fullfile(root, ""icd"", ""*.m""));");
            testCase.plant("icd/old_buses.m", "y = 1;");
            testCase.plant("tests/dataTest.m", "fileread('golden.json');");
            testCase.plant("tests/wholeTest.m", "system('git ls-files');");
            testCase.git("init -q");
            testCase.commit("start");
            testCase.git("branch base");
        end
    end

    methods (Test)
        function selectsTheDependentTests(testCase, change)
            parts = split(change, "|");
            testCase.plant(parts(1), "z = 0;");
            if startsWith(parts(1), "tests/") && endsWith(parts(1), "navTest.m")
                testCase.plant(parts(1), "nav.route(); z = 0;");
            end
            testCase.verifySelection("tests/" + split(parts(2), ",") + ".m");
        end

        function unmappedFileRunsEverything(testCase, unmapped)
            testCase.plant(unmapped, "z");
            selection = affected_tests(testCase.Repo, "base");
            testCase.verifyTrue(selection.all);
            testCase.verifySubstring(selection.reason, unmapped);
        end

        function noChangeSelectsNothing(testCase)
            selection = affected_tests(testCase.Repo, "base");
            testCase.verifyFalse(selection.all);
            testCase.verifyEmpty(selection.files);
            testCase.verifyEmpty(selection.changed);
        end

        function committedAndStagedChangesCount(testCase)
            testCase.plant("src/+geo/turn.m", "y = 5;");
            testCase.commit("geo");
            testCase.plant("tools/audit.m", "y = 5;");
            testCase.git("add -A");
            testCase.verifySelection("tests/" + ["auditTest"; "importTest"; "wholeTest"] + ".m");
        end

        function changesOnTheBaseSinceTheForkDoNotCount(testCase)
            testCase.git("checkout -q -b work");
            testCase.plant("src/+geo/turn.m", "y = 5;");
            testCase.commit("geo");
            testCase.git("checkout -q base");
            testCase.plant("src/+ctrl/gain.m", "y = 5;");
            testCase.commit("gain on the base");
            testCase.git("checkout -q work");
            testCase.verifySelection("tests/" + ["importTest"; "wholeTest"] + ".m");
        end

        function deletedAndRenamedFilesSelectTheirUsers(testCase)
            testCase.git("mv src/+geo/turn.m src/+geo/rotate.m");
            delete(fullfile(testCase.Repo, "tools", "audit.m"));
            delete(fullfile(testCase.Repo, "tests", "navTest.m"));   % a deleted test is not selected
            testCase.verifySelection("tests/" + ["auditTest"; "importTest"; "wholeTest"] + ".m");
        end

        function scanOfAnUnknownFolderReadsTheWholeRepo(testCase)
            testCase.plant("tests/upTest.m", "dir(fullfile(fileparts(mfilename(""fullpath"")), "".."", ""config"", ""**"", ""*.m""));");
            testCase.plant("tests/quoteTest.m", "feval(""audit"");");
            testCase.plant("tests/bareTest.m", "x = audit   % no brackets");
            testCase.plant("tests/directDirTest.m", "dir('config/*.m');");
            testCase.plant("tests/splitTest.m", ["dir(fullfile(root, ..."; "    'icd', '*.m'));"]);
            testCase.plant("tests/generatedTest.m", "dir(fullfile(out, ""*.c""));");
            testCase.plant("tests/listTest.m", "names = [""navTest"", ""auditTest""];");
            testCase.plant("tests/childTest.m", "classdef childTest < matlab.unittest.TestCase & navTest");
            testCase.plant("tests/storedTest.m", "load_system('model_data.sldd');");
            testCase.plant("tools/build_dictionary.m", "dir(fullfile(root, ""config"", ""**"", ""*.m""));");
            testCase.commit("more scans");
            testCase.git("branch -f base");
            testCase.plant("docs/note.md", "changed");
            testCase.verifySelection("tests/" + ["directDirTest"; "upTest"; "wholeTest"] + ".m");
            testCase.plant("tools/audit.m", "y = 5;");
            testCase.verifySelection("tests/" + ["auditTest"; "bareTest"; "directDirTest"; "quoteTest"; "upTest"; "wholeTest"] + ".m");
            delete(fullfile(testCase.Repo, "tools", "audit.m"));
            testCase.git("checkout -q -- .");
            testCase.plant("tests/navTest.m", "nav.route(); z = 0;");
            testCase.verifySelection("tests/" + ["childTest"; "directDirTest"; "navTest"; "upTest"; "wholeTest"] + ".m");
            testCase.git("checkout -q -- .");
            testCase.plant("icd/old_buses.m", "y = 7;");
            testCase.verifySelection("tests/" + ["directDirTest"; "flatTest"; "splitTest"; "upTest"; "wholeTest"] + ".m");
            testCase.git("checkout -q -- .");
            testCase.plant("config/base_params.m", "y = 7;");
            selection = affected_tests(testCase.Repo, "base");
            testCase.verifyTrue(ismember("tests/storedTest.m", selection.files));
        end

        function helperOfTheGateSelectsTheGateTests(testCase)
            testCase.plant("tools/check.m", "gateHelper(1); loop_demo();");
            testCase.plant("tools/gateHelper.m", "y = 1;");
            testCase.plant("tests/gateTest.m", "check(1);");
            testCase.commit("gate");
            testCase.git("branch -f base");
            testCase.plant("tools/gateHelper.m", "y = 2;");
            testCase.verifySelection("tests/" + ["gateTest"; "wholeTest"] + ".m");
        end

        function unknownBaseRunsEverything(testCase)
            selection = affected_tests(testCase.Repo, "origin/main");
            testCase.verifyTrue(selection.all);
            testCase.verifySubstring(selection.reason, "origin/main");
        end

        function thisRepoSelectsTheUsersOfAFunction(testCase)
            % The rules on the real files: the model calls the rate controller only through a script in a string.
            testCase.copyThisRepo();
            file = fullfile(testCase.Repo, "src", "+ctrl", "rateControl.m");
            writelines("% touched", file, "WriteMode", "append");
            selection = affected_tests(testCase.Repo, "base");
            testCase.assertFalse(selection.all, selection.reason);
            testCase.verifyTrue(all(ismember("tests/" + ["ctrlRateTest", "ctrlRateCodegenTest", "runLoopGoldenTest", ...
                "modelEquivalenceTest", "firstFlightAcceptanceTest"] + ".m", selection.files)));
            testCase.verifyFalse(any(ismember("tests/" + ["allocTest", "framesTest", "propulsionRotorTest", ...
                "plantGroundContactTest", "checkGateTest"] + ".m", selection.files)));
        end
    end

    methods
        function verifySelection(testCase, expected)
            selection = affected_tests(testCase.Repo, "base");
            testCase.verifyFalse(selection.all, selection.reason);
            testCase.verifyEqual(selection.files, sort(expected(:)));
        end

        function copyThisRepo(testCase)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            repo = string(fileparts(fileparts(mfilename("fullpath"))));
            testCase.Repo = string(fixture.Folder);
            [status, out] = system(sprintf('git -C "%s" ls-files', repo));
            testCase.assertEqual(status, 0, out);
            for file = reshape(splitlines(strip(string(out))), 1, [])
                target = fullfile(testCase.Repo, file);
                if ~isfolder(fileparts(target)), mkdir(fileparts(target)); end
                copyfile(fullfile(repo, file), target);
            end
            testCase.git("init -q");
            testCase.commit("start");
            testCase.git("branch base");
        end

        function plant(testCase, file, lines)
            target = fullfile(testCase.Repo, file);
            if ~isfolder(fileparts(target)), mkdir(fileparts(target)); end
            writelines(lines, target);
        end

        function commit(testCase, message)
            testCase.git("add -A");
            testCase.git("-c user.name=test -c user.email=test@example.invalid commit -qm """ + message + """");
        end

        function git(testCase, args)
            [status, out] = system(sprintf('git -C "%s" %s', testCase.Repo, args));
            testCase.assertEqual(status, 0, out);
        end
    end
end
