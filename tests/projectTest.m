classdef projectTest < matlab.unittest.TestCase
    % The MATLAB Project and the generated data dictionary, on a fresh copy of the tracked files.

    properties (Constant)
        DictionaryName = "model_data.sldd"
    end

    properties
        Root
        CacheDir
    end

    methods (TestClassSetup)
        function closeOpenProject(testCase)
            % Only one project can be open: close the caller's and reopen it afterwards.
            repo = fileparts(fileparts(mfilename("fullpath")));
            open = matlab.project.rootProject;
            if ~isempty(open)
                previous = open.RootFolder;
                testCase.addTeardown(@() openProject(previous));
                close(open);
            end
            % After closing: the project may be what had tools/ and icd/ on the path.
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(repo, "tools")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(repo, "icd")));
        end
    end

    methods (TestMethodSetup)
        function copyTrackedFiles(testCase)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.Root = string(fixture.Folder);
            repo = string(fileparts(fileparts(mfilename("fullpath"))));
            [st, out] = system(sprintf('git -C "%s" ls-files', repo));
            testCase.assertEqual(st, 0, out);
            for f = reshape(splitlines(strip(string(out))), 1, [])
                target = fullfile(testCase.Root, f);
                if ~isfolder(fileparts(target))
                    mkdir(fileparts(target));
                end
                copyfile(fullfile(repo, f), target);
            end
            if isfolder(fullfile(testCase.Root, "config"))
                rmdir(fullfile(testCase.Root, "config"), "s");  % each test writes its own
            end
            startDir = pwd;
            testCase.addTeardown(@() cd(startDir));
            testCase.addTeardown(@closeAnyProject);
            testCase.isolateCacheFolders();
        end
    end

    methods (Test)
        function openingBuildsTheDictionaryWithoutErrorOrWarning(testCase)
            lastwarn("");
            output = evalc("openProject(testCase.Root);");

            testCase.verifyEqual(string(lastwarn), "");
            testCase.verifyFalse(contains(output, ["Warning", "Error", "Problem"], "IgnoreCase", true), output);
            testCase.verifyEmpty(testCase.busMismatches());
            onPath = string(split(path, pathsep));
            testCase.verifyTrue(all(ismember( ...
                [testCase.Root, fullfile(testCase.Root, "tools"), fullfile(testCase.Root, "icd")], onPath)));
        end

        function reopeningOverAnExistingDictionaryIsClean(testCase)
            proj = openProject(testCase.Root);
            close(proj);
            lastwarn("");

            output = evalc("openProject(testCase.Root);");

            testCase.verifyEqual(string(lastwarn), "");
            testCase.verifyFalse(contains(output, ["Warning", "Error", "Problem"], "IgnoreCase", true), output);
            testCase.verifyEmpty(testCase.busMismatches());
        end

        function startupScriptOpensTheProject(testCase)
            run(fullfile(testCase.Root, "startup.m"));

            opened = matlab.project.rootProject;
            testCase.assertNotEmpty(opened);
            testCase.verifyEqual(opened.RootFolder, testCase.Root);
        end

        function dictionaryHoldsExactlyTheIcdBuses(testCase)
            build_dictionary(testCase.Root);

            testCase.verifyEmpty(testCase.busMismatches());
        end

        function alteredBusIsDetected(testCase)
            build_dictionary(testCase.Root);
            dictionary = Simulink.data.dictionary.open(testCase.dictionaryFile());
            entry = getEntry(getSection(dictionary, "Design Data"), "ImuSample");
            bus = getValue(entry);
            bus.Elements(2).DocUnits = 'deg/s';
            setValue(entry, bus);
            saveChanges(dictionary);
            close(dictionary);

            testCase.verifyEqual(testCase.busMismatches(), "ImuSample");
        end

        function px4BookkeepingFolderIsSkippedForAnyRootSpelling(testCase)
            % config/px4 holds a table and a checker that needs an argument: not model data. A relative root must
            % skip it too (dir returns absolute folders).
            testCase.writeConfig("vehicle/mass_properties.m", "s = struct('mass_kg', 1.5);");
            testCase.writeConfig("px4/needs_argument.m", "s = struct('x', 1);");
            writelines(["function s = needs_argument(arg)"; "s = struct('x', arg);"; "end"], ...
                fullfile(testCase.Root, "config", "px4", "needs_argument.m"));

            original = cd(testCase.Root);
            restore = onCleanup(@() cd(original));
            build_dictionary(".");
            clear restore

            [names, ~] = testCase.dictionaryEntries();
            testCase.verifyTrue(ismember("mass_kg", names));
            testCase.verifyFalse(ismember("x", names));
        end

        function scenarioFolderIsSkipped(testCase)
            % config/scenario holds case arrays for tools/run_campaign.m (ADR-0006 D56): not model data.
            testCase.writeConfig("vehicle/mass_properties.m", "s = struct('mass_kg', 1.5);");
            testCase.writeConfig("scenario/some_cases.m", "s = struct('name', {'a', 'b'});");

            build_dictionary(testCase.Root);

            [names, ~] = testCase.dictionaryEntries();
            testCase.verifyTrue(ismember("mass_kg", names));
            testCase.verifyFalse(ismember("name", names));
        end

        function configEntriesAreAdded(testCase)
            testCase.writeConfig("vehicle/mass_properties.m", ...
                "s = struct('mass_kg', 1.5, 'gain', Simulink.Parameter(2));");

            build_dictionary(testCase.Root);

            [names, values] = testCase.dictionaryEntries();
            expected = [string(fieldnames(icd_buses())); string(fieldnames(testCase.modelEntries())); "mass_kg"; "gain"];
            testCase.verifyEqual(sort(names), sort(expected));
            testCase.verifyEqual(values{names == "mass_kg"}, 1.5);
            testCase.verifyClass(values{names == "gain"}, "Simulink.Parameter");
        end

        function enumConfigBuildsWithTheProjectClosedAndSrcOffThePath(testCase)
            % config/vehicle/rotor_params.m holds propulsion.*Model enums (ADR-0005 D31): build_dictionary(root) must
            % resolve them from root/src with no project open and no src folder on the caller's path (issue #85).
            repo = fileparts(fileparts(mfilename("fullpath")));
            mkdir(fullfile(testCase.Root, "config", "vehicle"));
            for f = ["rotor_params.m", "rigid_body_params.m", "motor_params.m"]
                copyfile(fullfile(repo, "config", "vehicle", f), fullfile(testCase.Root, "config", "vehicle", f));
            end
            original = path;
            testCase.addTeardown(@() path(original));
            entries = string(split(original, pathsep));
            srcFolders = [string(fullfile(repo, "src")), string(fullfile(testCase.Root, "src"))];
            entries = entries(ismember(entries, srcFolders) | startsWith(entries, srcFolders + filesep));
            for e = reshape(entries, 1, [])
                rmpath(e);
            end
            testCase.assertEmpty(matlab.project.rootProject);
            testCase.unloadClasses();
            testCase.assertEmpty(which("propulsion.PropellerModel"), "src is off the path");
            cleanPath = path;
            lastwarn("");

            build_dictionary(testCase.Root);

            testCase.verifyEqual(string(lastwarn), "", "no warning (check fails on one)");
            testCase.verifyEqual(path, cleanPath, "the caller's path is restored");
            testCase.verifyEmpty(which("propulsion.PropellerModel"));
            addpath(fullfile(testCase.Root, "src"));   % to read the enum values back
            [names, values] = testCase.dictionaryEntries();
            testCase.verifyTrue(all(ismember(["p_rotor", "p_propulsion", "rigid_body_params", "motor_params"], names)));
            level = values{names == "p_propulsion"}.level;
            testCase.verifyEqual(level.propeller, propulsion.PropellerModel.gzHover);
            testCase.verifyEqual(level.motor, propulsion.MotorModel.gzLag);
            testCase.verifyEqual(level.esc, propulsion.EscModel.passThrough);
            testCase.verifyEqual(level.rotor_body, propulsion.RotorBodyModel.reactionOnly);
            testCase.verifyNumElements(values{names == "p_rotor"}, 4);
        end

        function failedBuildRestoresThePath(testCase)
            % The path is restored on the error paths too (onCleanup in build_dictionary), not only on success.
            testCase.writeConfig("broken.m", "s = 42;");
            before = path;
            testCase.verifyError(@() build_dictionary(testCase.Root), "build_dictionary:config");
            testCase.verifyEqual(path, before);
            testCase.writeConfig("unstorable.m", "s = struct('handle', @sin);");
            delete(fullfile(testCase.Root, "config", "broken.m"));
            testCase.verifyError(@() build_dictionary(testCase.Root), ?MException);
            testCase.verifyEqual(path, before);
        end

        function duplicateEntryNameErrors(testCase)
            testCase.writeConfig("first.m", "s = struct('mass_kg', 1);");
            testCase.writeConfig("second.m", "s = struct('mass_kg', 2);");

            testCase.verifyError(@() build_dictionary(testCase.Root), "build_dictionary:duplicate");
        end

        function configCannotRedefineABus(testCase)
            testCase.writeConfig("clash.m", "s = struct('ImuSample', 1);");

            testCase.verifyError(@() build_dictionary(testCase.Root), "build_dictionary:duplicate");
        end

        function configCannotAddABus(testCase)
            testCase.writeConfig("extra.m", "s = struct('ExtraBus', Simulink.Bus);");

            testCase.verifyError(@() build_dictionary(testCase.Root), "build_dictionary:config");
        end

        function missingIcdIsNotResolvedFromElsewhere(testCase)
            delete(fullfile(testCase.Root, "icd", "icd_buses.m"));

            testCase.verifyError(@() build_dictionary(testCase.Root), "build_dictionary:noIcd");
        end

        function unstorableEntryLeavesNoPartialDictionary(testCase)
            testCase.writeConfig("unstorable.m", "s = struct('handle', @sin);");

            failed = false;
            try
                build_dictionary(testCase.Root);
            catch
                failed = true;
            end

            testCase.verifyTrue(failed);
            testCase.verifyFalse(isfile(testCase.dictionaryFile()));
        end

        function failedBuildLeavesNoStaleDictionary(testCase)
            build_dictionary(testCase.Root);
            testCase.writeConfig("broken.m", "s = 42;");

            testCase.verifyError(@() build_dictionary(testCase.Root), "build_dictionary:config");
            testCase.verifyFalse(isfile(testCase.dictionaryFile()));
        end

        function buildingTwiceSucceeds(testCase)
            build_dictionary(testCase.Root);
            build_dictionary(testCase.Root);

            testCase.verifyEmpty(testCase.busMismatches());
        end

        function reopeningRebuildsADeletedDictionary(testCase)
            proj = openProject(testCase.Root);
            close(proj);
            delete(testCase.dictionaryFile());

            openProject(testCase.Root);

            testCase.verifyEmpty(testCase.busMismatches());
        end

        function gitStatusIsCleanAfterOpenAndClose(testCase)
            testCase.commitAll();
            testCase.git("-c user.name=test -c user.email=test@example.invalid commit -qm copy");

            proj = openProject(testCase.Root);
            close(proj);

            testCase.verifyEqual(testCase.git("status --porcelain --untracked-files=all"), "");
        end

        function checkOpensTheProjectAndClosesIt(testCase)
            testCase.replaceTests(sprintf([ ...
                'p = matlab.project.rootProject;\n' ...
                'assert(~isempty(p) && p.RootFolder == "%s")'], testCase.Root));

            output = evalc("check(testCase.Root)");

            testCase.verifySubstring(output, "CHECK PASSED");
            testCase.verifyEmpty(matlab.project.rootProject);
        end

        function checkLeavesThePathAsItWas(testCase)
            testCase.replaceTests("assert(true)");
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(testCase.Root, "tools")));
            before = path;

            evalc("check(testCase.Root)");

            testCase.verifyEqual(sort(split(string(path), pathsep)), sort(split(string(before), pathsep)));
        end

        function checkWithARelativeRootClosesTheProject(testCase)
            testCase.replaceTests("assert(true)");
            cd(testCase.Root);

            evalc("check('.')");

            testCase.verifyEmpty(matlab.project.rootProject);
        end

        function checkAcceptsARootRelativeToAnotherFolder(testCase)
            testCase.replaceTests("assert(true)");
            [parent, name] = fileparts(testCase.Root);
            cd(parent);

            output = evalc("check(name)");

            testCase.verifySubstring(output, "CHECK PASSED");
            testCase.verifyEmpty(matlab.project.rootProject);
        end

        function startupSetsTheCacheFolders(testCase)
            % Issue #95 criterion 1: UCR_CACHE_DIR wins; both folders are created.
            target = fullfile(testCase.CacheDir, "chosen");
            setenv("UCR_CACHE_DIR", target);
            setenv("XDG_CACHE_HOME", fullfile(testCase.CacheDir, "xdg"));   % UCR_CACHE_DIR wins

            run(fullfile(testCase.Root, "startup.m"));

            testCase.verifyEqual(string(Simulink.fileGenControl("get", "CacheFolder")), string(target));
            testCase.verifyEqual(string(Simulink.fileGenControl("get", "CodeGenFolder")), string(target));
            testCase.verifyTrue(isfolder(target));
        end

        function defaultFolderIsUnderXdgCacheHomeAndReleaseName(testCase)
            setenv("UCR_CACHE_DIR", "");
            xdg = fullfile(testCase.CacheDir, "xdg");
            setenv("XDG_CACHE_HOME", xdg);
            expected = fullfile(xdg, "uav-control-research", version("-release"));

            set_cache_folders(testCase.Root);

            testCase.verifyEqual(string(Simulink.fileGenControl("get", "CacheFolder")), string(expected));
            testCase.verifyEqual(string(Simulink.fileGenControl("get", "CodeGenFolder")), string(expected));
            testCase.verifyTrue(isfolder(expected));
        end

        function defaultFolderFallsBackToHomeDotCache(testCase)
            setenv("UCR_CACHE_DIR", "");
            setenv("XDG_CACHE_HOME", "");
            home = fullfile(testCase.CacheDir, "home");
            setenv("HOME", home);
            expected = fullfile(home, ".cache", "uav-control-research", version("-release"));

            set_cache_folders(testCase.Root);

            testCase.verifyEqual(string(Simulink.fileGenControl("get", "CacheFolder")), string(expected));
            testCase.verifyEqual(string(Simulink.fileGenControl("get", "CodeGenFolder")), string(expected));
            testCase.verifyTrue(isfolder(expected));
        end

        function noFolderSourceAtAllErrors(testCase)
            setenv("UCR_CACHE_DIR", "");
            setenv("XDG_CACHE_HOME", "");
            setenv("HOME", "");

            testCase.verifyError(@() set_cache_folders(testCase.Root), "set_cache_folders:noHome");
        end

        function folderInsideTheRepoIsRejected(testCase)
            % Criterion 2: the repo root itself, a child of it and a relative spelling are all rejected, and
            % nothing is created or changed.
            before = Simulink.fileGenControl("get", "CacheFolder");
            inside = fullfile(testCase.Root, "cache");
            cd(testCase.Root);
            for dirValue = [string(testCase.Root), string(inside), "cache", "./a/../cache"]
                setenv("UCR_CACHE_DIR", dirValue);
                testCase.verifyError(@() set_cache_folders(testCase.Root), "set_cache_folders:insideRepo");
            end
            testCase.verifyFalse(isfolder(inside));
            testCase.verifyEqual(Simulink.fileGenControl("get", "CacheFolder"), before);
        end

        function startupRejectsAFolderInsideTheRepo(testCase)
            setenv("UCR_CACHE_DIR", fullfile(testCase.Root, "cache"));

            startup = fullfile(testCase.Root, "startup.m");
            testCase.verifyError(@() runScript(startup), "set_cache_folders:insideRepo");
            testCase.verifyEmpty(matlab.project.rootProject, "a rejected startup leaves no project open");
        end

        function checkSetsTheCacheFoldersAndRestoresTheOnesItFound(testCase)
            % Criterion 3. The dummy test records both folders seen while check runs; the two found folders differ.
            target = fullfile(testCase.CacheDir, "during");
            setenv("UCR_CACHE_DIR", target);
            foundCache = fullfile(testCase.CacheDir, "foundCache");
            foundCodegen = fullfile(testCase.CacheDir, "foundCodegen");
            Simulink.fileGenControl("set", "CacheFolder", foundCache, "CodeGenFolder", foundCodegen, "createDir", true);
            seen = fullfile(testCase.CacheDir, "seen.txt");
            testCase.replaceTests(testCase.recordFolders(seen));
            before = path;

            evalc("check(testCase.Root)");

            testCase.verifyEqual(nonEmptyLines(seen), [string(target); string(target)]);
            testCase.verifyEqual(sort(split(string(path), pathsep)), sort(split(string(before), pathsep)));
            testCase.verifyEqual(string(Simulink.fileGenControl("get", "CacheFolder")), string(foundCache));
            testCase.verifyEqual(string(Simulink.fileGenControl("get", "CodeGenFolder")), string(foundCodegen));
        end

        function checkRestoresTheFoldersWhenTheGateFails(testCase)
            foundCache = fullfile(testCase.CacheDir, "foundCache");
            foundCodegen = fullfile(testCase.CacheDir, "foundCodegen");
            Simulink.fileGenControl("set", "CacheFolder", foundCache, "CodeGenFolder", foundCodegen, "createDir", true);
            testCase.replaceTests("assert(false)");

            testCase.verifyError(@() quietCheck(testCase.Root), "check:failed");

            testCase.verifyEmpty(matlab.project.rootProject);
            testCase.verifyEqual(string(Simulink.fileGenControl("get", "CacheFolder")), string(foundCache));
            testCase.verifyEqual(string(Simulink.fileGenControl("get", "CodeGenFolder")), string(foundCodegen));
        end

        function checkWithAFolderInsideTheRepoLeavesNothingBehind(testCase)
            setenv("UCR_CACHE_DIR", fullfile(testCase.Root, "cache"));
            testCase.replaceTests("assert(true)");
            before = path;
            foundCache = Simulink.fileGenControl("get", "CacheFolder");

            testCase.verifyError(@() quietCheck(testCase.Root), "set_cache_folders:insideRepo");

            testCase.verifyEmpty(matlab.project.rootProject);
            testCase.verifyEqual(path, before);
            testCase.verifyEqual(Simulink.fileGenControl("get", "CacheFolder"), foundCache);
            testCase.verifyFalse(isfolder(fullfile(testCase.Root, "cache")));
        end

        function checkLeavesTheCacheFoldersOfAnOpenProjectAlone(testCase)
            % The folders belong to whoever opened the project (startup.m); check changes neither, not even while
            % it runs.
            foundCache = fullfile(testCase.CacheDir, "foundCache");
            foundCodegen = fullfile(testCase.CacheDir, "foundCodegen");
            Simulink.fileGenControl("set", "CacheFolder", foundCache, "CodeGenFolder", foundCodegen, "createDir", true);
            setenv("UCR_CACHE_DIR", fullfile(testCase.CacheDir, "other"));
            seen = fullfile(testCase.CacheDir, "seen.txt");
            testCase.replaceTests(testCase.recordFolders(seen));
            openProject(testCase.Root);

            evalc("check(testCase.Root)");

            testCase.verifyEqual(nonEmptyLines(seen), [string(foundCache); string(foundCodegen)]);
            testCase.verifyEqual(string(Simulink.fileGenControl("get", "CacheFolder")), string(foundCache));
            testCase.verifyEqual(string(Simulink.fileGenControl("get", "CodeGenFolder")), string(foundCodegen));
            testCase.verifyFalse(isfolder(fullfile(testCase.CacheDir, "other")));
        end

        function aLinkIntoTheRepoIsRejectedBeforeAnythingIsCreated(testCase)
            % Links are followed before the check, also when the target does not exist yet and before a "..".
            testCase.assumeTrue(isunix, "needs symbolic links");
            sub = fullfile(testCase.Root, "src");
            link = fullfile(testCase.CacheDir, "link");
            subLink = fullfile(testCase.CacheDir, "sublink");
            testCase.assertEqual(system(sprintf('ln -s "%s" "%s" && ln -s "%s" "%s"', ...
                testCase.Root, link, sub, subLink)), 0);
            before = Simulink.fileGenControl("get", "CacheFolder");
            gone = fullfile(testCase.CacheDir, "no_such_dir");
            for dirValue = [fullfile(link, "newdir"), link, fullfile(subLink, ".."), fullfile(subLink, "..", "newdir"), ...
                    fullfile(gone, "..", "link", "newdir")]
                setenv("UCR_CACHE_DIR", dirValue);
                testCase.verifyError(@() set_cache_folders(testCase.Root), "set_cache_folders:insideRepo", dirValue);
            end
            testCase.verifyFalse(isfolder(fullfile(testCase.Root, "newdir")));
            testCase.verifyEqual(Simulink.fileGenControl("get", "CacheFolder"), before);
        end

        function aSiblingWithTheSamePrefixIsAccepted(testCase)
            sibling = testCase.Root + "-cache";
            testCase.addTeardown(@() rmdirQuiet(sibling));
            setenv("UCR_CACHE_DIR", sibling);

            set_cache_folders(testCase.Root);

            testCase.verifyEqual(string(Simulink.fileGenControl("get", "CacheFolder")), sibling);
        end

        function checkLeavesAnOpenProjectOpen(testCase)
            testCase.replaceTests("assert(true)");
            openProject(testCase.Root);

            evalc("check(testCase.Root)");

            testCase.verifyNotEmpty(matlab.project.rootProject);
        end

        function checkFailsWhenTheDictionaryBuildWarns(testCase)
            testCase.replaceTests("assert(true)");
            testCase.writeConfig("noisy.m", "warning('x:y', 'noisy config'); s = struct('mass_kg', 1);");
            testCase.commitAll();

            output = evalc("try, check(testCase.Root); catch err, disp(err.identifier); end");

            testCase.verifySubstring(output, "check:failed");
            testCase.verifySubstring(output, "build_dictionary warned: noisy config");
        end

        function checkFailsWhenTheDictionaryCannotBeBuilt(testCase)
            testCase.replaceTests("assert(true)");
            testCase.writeConfig("broken.m", "s = 42;");
            testCase.commitAll();

            output = evalc("try, check(testCase.Root); catch err, disp(err.identifier); end");

            testCase.verifySubstring(output, "check:failed");
            testCase.verifySubstring(output, "build_dictionary failed");
        end
    end

    methods
        function body = recordFolders(~, file)
            % Dummy-test body that writes CacheFolder and CodeGenFolder, one per line, to file.
            body = sprintf(['writelines([string(Simulink.fileGenControl("get", "CacheFolder")); ' ...
                'string(Simulink.fileGenControl("get", "CodeGenFolder"))], "%s")'], file);
        end

        function isolateCacheFolders(testCase)
            % Tests must not touch the user's real Simulink cache folders or environment (issue #95).
            tmp = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.CacheDir = string(tmp.Folder);
            for name = ["UCR_CACHE_DIR", "XDG_CACHE_HOME", "HOME"]
                if isenv(name)
                    testCase.addTeardown(@setenv, name, getenv(name));
                else
                    testCase.addTeardown(@unsetenv, name);
                end
            end
            cache = Simulink.fileGenControl("get", "CacheFolder");
            codegen = Simulink.fileGenControl("get", "CodeGenFolder");
            testCase.addTeardown(@Simulink.fileGenControl, "set", "CacheFolder", cache, ...
                "CodeGenFolder", codegen, "createDir", true);
            setenv("UCR_CACHE_DIR", fullfile(testCase.CacheDir, "default"));
        end

        function file = dictionaryFile(testCase)
            file = fullfile(testCase.Root, testCase.DictionaryName);
        end

        function unloadClasses(~)
            % The classes of an earlier test stay loaded in the session and make which answer "Not on MATLAB path" for a
            % folder that is off the path: clear them before that is looked at (issue #389).
            clear classes
        end

        function [names, values] = dictionaryEntries(testCase)
            original = path;
            restore = onCleanup(@() path(original));
            addpath(fullfile(testCase.Root, "src"));   % the enum values of the selectors
            dictionary = Simulink.data.dictionary.open(testCase.dictionaryFile());
            closeDictionary = onCleanup(@() close(dictionary));
            entries = find(getSection(dictionary, "Design Data"));
            names = strings(numel(entries), 1);
            values = cell(numel(entries), 1);
            for i = 1:numel(entries)
                names(i) = entries(i).Name;
                values{i} = getValue(entries(i));
            end
        end

        function signals = modelEntries(testCase)
            % Entries for the model of the repo under test: models.signalObjects (ADR-0006 D78 rule 6) and the variant
            % selectors at L0 with their conditions (D77). src is on the path only for the call.
            original = path;
            restore = onCleanup(@() path(original));
            addpath(fullfile(testCase.Root, "src"));
            signals = models.signalObjects();
            for part = reshape(string(fieldnames(variant_sets().x500_L0)), 1, [])
                level = variant_sets().x500_L0.(part);
                signals.("variant_" + part) = Simulink.Parameter(level);
                for member = reshape(enumeration(level), 1, [])
                    signals.("variant_" + part + "_" + string(member)) = ...
                        Simulink.VariantExpression(char("variant_" + part + " == " + int32(member)));
                end
            end
        end

        function bad = busMismatches(testCase)
            % Names that are missing, extra or different from icd_buses() and modelEntries, the only entries
            % without config/.
            buses = icd_buses();
            original = path;
            restore = onCleanup(@() path(original));
            addpath(fullfile(testCase.Root, "src"));   % the enum values of the selectors
            signals = testCase.modelEntries();
            for name = reshape(string(fieldnames(signals)), 1, [])
                buses.(name) = signals.(name);
            end
            expected = string(fieldnames(buses));
            [names, values] = testCase.dictionaryEntries();
            bad = setxor(names, expected);
            for name = reshape(intersect(names, expected), 1, [])
                if ~isequal(values{names == name}, buses.(name))
                    bad(end+1) = name; %#ok<AGROW>
                end
            end
            bad = reshape(bad, 1, []);
        end

        function writeConfig(testCase, relativePath, body)
            file = fullfile(testCase.Root, "config", relativePath);
            if ~isfolder(fileparts(file))
                mkdir(fileparts(file));
            end
            [~, name] = fileparts(file);
            writelines(["function s = " + name + "()"; body; "end"], file);
        end

        function replaceTests(testCase, body)
            % The copied tests would run this file again inside check: keep one dummy test.
            rmdir(fullfile(testCase.Root, "tests"), "s");
            mkdir(fullfile(testCase.Root, "tests"));
            writelines(["function tests = dummyTest"
                "tests = functiontests(localfunctions);"
                "end"
                "function testDummy(~)"
                string(body)
                "end"], fullfile(testCase.Root, "tests", "dummyTest.m"));
            testCase.commitAll();
        end

        function commitAll(testCase)
            testCase.git("init -q");
            testCase.git("add -A");
        end

        function out = git(testCase, args)
            [st, out] = system(sprintf('git -C "%s" %s', testCase.Root, args));
            testCase.assertEqual(st, 0, out);
            out = strip(string(out));
        end
    end
end

function lines = nonEmptyLines(file)
lines = strip(string(readlines(file)));
lines = lines(lines ~= "");
end

function rmdirQuiet(folder)
if isfolder(folder)
    state = warning("off", "all");   % the folder is on the path (fileGenControl); removing it warns
    restore = onCleanup(@() warning(state));
    rmdir(folder, "s");
end
end

function quietCheck(root)
evalc("check(root)");
end

function runScript(file)
run(file);
end

function closeAnyProject()
open = matlab.project.rootProject;
if ~isempty(open)
    close(open);
end
end
