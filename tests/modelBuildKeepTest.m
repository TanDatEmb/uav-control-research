classdef modelBuildKeepTest < matlab.unittest.TestCase
    % tools/build_first_flight_model.m with its default target replaces the committed .slx only when the canonical dump
    % (tools/model_dump.m) differs (issue #108). Every save writes other bytes, so a rebuild of an unchanged script used
    % to dirty `git status`. The tests run on a copy of the script in a temporary repo root (the script finds its root
    % from its own folder), so the real models/ folder is never written. Needs the project open (bus types).

    properties
        Root        % temporary repo root: tools/, models/, model_data.sldd
        RealRoot
        Model = "uav_first_flight";
    end

    methods (TestMethodSetup)
        function makeRoot(testCase)
            testCase.RealRoot = string(fileparts(fileparts(mfilename("fullpath"))));
            testCase.Root = string(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder);
            mkdir(fullfile(testCase.Root, "tools"));
            mkdir(fullfile(testCase.Root, "models"));
            copyfile(fullfile(testCase.RealRoot, "model_data.sldd"), testCase.Root);
            copyfile(fullfile(testCase.RealRoot, "models", testCase.Model + ".slx"), fullfile(testCase.Root, "models"));
            testCase.copyScript(@(text) text);
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(testCase.Root, "tools")));
            testCase.addTeardown(@() modelBuildKeepTest.close(testCase.Model));
            modelBuildKeepTest.close(testCase.Model);
        end
    end

    methods (Test)
        function unchangedBuildKeepsFile(testCase)
            before = modelBuildKeepTest.bytes(testCase.committed());
            stamp = dir(testCase.committed()).datenum;
            pause(1.1);
            first = build_first_flight_model();
            second = build_first_flight_model();
            testCase.verifyEqual(string(first), testCase.committed());
            testCase.verifyEqual(string(second), testCase.committed());
            testCase.verifyEqual(modelBuildKeepTest.bytes(testCase.committed()), before, "bytes changed");
            testCase.verifyEqual(dir(testCase.committed()).datenum, stamp, "file was written");
            testCase.verifyFalse(bdIsLoaded(testCase.Model), "model left loaded");
        end

        function changedScriptReplacesFile(testCase)
            before = modelBuildKeepTest.bytes(testCase.committed());
            original = fileread(fullfile(testCase.Root, "tools", "build_first_flight_model.m"));
            testCase.copyScript(@(text) strrep(text, '"StopTime", "p.n_steps * p.dt0"', '"StopTime", "2 * p.n_steps * p.dt0"'));
            testCase.assertNotEqual(fileread(fullfile(testCase.Root, "tools", "build_first_flight_model.m")), original);
            file = build_first_flight_model();
            testCase.verifyEqual(string(file), testCase.committed());
            testCase.verifyNotEqual(modelBuildKeepTest.bytes(testCase.committed()), before);
            load_system(testCase.committed());
            testCase.verifyEqual(string(get_param(testCase.Model, "StopTime")), "2 * p.n_steps * p.dt0");
        end

        function missingFileIsCreated(testCase)
            delete(testCase.committed());
            file = build_first_flight_model();
            testCase.verifyEqual(string(file), testCase.committed());
            testCase.verifyTrue(isfile(testCase.committed()));
        end

        function explicitFolderAlwaysBuilds(testCase)
            before = modelBuildKeepTest.bytes(testCase.committed());
            folder = string(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder);
            file = build_first_flight_model(folder);
            testCase.verifyEqual(string(file), fullfile(folder, testCase.Model + ".slx"));
            testCase.verifyTrue(isfile(file));
            testCase.verifyEqual(modelBuildKeepTest.bytes(testCase.committed()), before, "models/ is not touched");
            % Unlike the default target, an explicit folder is rebuilt even when the model is unchanged.
            first = modelBuildKeepTest.bytes(file);
            build_first_flight_model(folder);
            testCase.verifyNotEqual(modelBuildKeepTest.bytes(file), first, "explicit folder was not rewritten");
        end

        function unreadableCommittedFileIsReplaced(testCase)
            fid = fopen(testCase.committed(), "w");
            fwrite(fid, "not a model");
            fclose(fid);
            testCase.verifyWarning(@() build_first_flight_model(), "build_first_flight_model:committedUnreadable");
            load_system(testCase.committed());
            testCase.verifyEqual(string(get_param(testCase.Model, "SolverType")), "Fixed-step");
        end

        function noScratchFolderLeft(testCase)
            % The copy of the script makes its temporary names in a folder of this test: other MATLAB sessions add and
            % remove tp* folders in the shared temp folder during the build.
            folder = string(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder);
            script = fileread(fullfile(testCase.Root, "tools", "build_first_flight_model.m"));
            testCase.assertNumElements(regexp(script, '\<(tempname|tempdir)\>'), 1, "a temporary place this test does not watch");
            patched = strrep(script, 'scratch = tempname;', char("scratch = tempname(""" + folder + """);"));
            testCase.assertNotEqual(patched, script);
            testCase.copyScript(@(~) patched);
            testCase.assertEqual(string(build_first_flight_model()), testCase.committed(), "the patched copy ran");
            left = setdiff(string({dir(folder).name}), [".", ".."]);
            testCase.verifyEmpty(left, "the build left its scratch folder");
        end
    end

    methods
        function file = committed(testCase)
            file = fullfile(testCase.Root, "models", testCase.Model + ".slx");
        end

        function copyScript(testCase, edit)
            text = fileread(fullfile(testCase.RealRoot, "tools", "build_first_flight_model.m"));
            edited = edit(text);
            fid = fopen(fullfile(testCase.Root, "tools", "build_first_flight_model.m"), "w");
            fwrite(fid, edited);
            fclose(fid);
            clear("build_first_flight_model");
        end
    end

    methods (Static)
        function data = bytes(file)
            fid = fopen(file, "r");
            data = fread(fid, Inf, "*uint8");
            fclose(fid);
        end

        function close(model)
            if bdIsLoaded(model)
                close_system(model, 0);
            end
        end
    end
end
