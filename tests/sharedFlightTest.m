classdef sharedFlightTest < matlab.unittest.TestCase
    % tests/sharedFlight.m (issue #148): a kept flight comes back only for the same code, config and model. Stand-ins that count
    % their calls fly here; the real flights are compared in modelEquivalenceTest and runLoopGoldenTest.
    % Needs the project open (model_data.sldd).

    properties
        Root
        Kept     % what the other test files left in the store
        Calls    % containers.Map: count, and what the last flight saw
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            testCase.Root = string(fileparts(fileparts(mfilename("fullpath"))));
            for folder = ["src", "tools", "config", "config/vehicle", "config/alloc", "config/ctrl", "config/estimator", ...
                    "config/profiles", "config/env", "config/power"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(testCase.Root, folder)));
            end
        end

        function keepTheRealResults(testCase)
            % The stand-ins compile nothing: afterwards the other test files get their flights and compile folder back.
            kept = getappdata(groot, "sharedFlight");
            testCase.addTeardown(@() setappdata(groot, "sharedFlight", kept));
            testCase.Kept = kept;
        end
    end

    methods (TestMethodSetup)
        function countFromZero(testCase)
            % A flight of another cfg takes the place of what the test before left.
            other = testCase.cfg();
            other.duration_s = 1;
            testCase.Calls = sharedFlightTest.counter();
            testCase.loop(other);
            testCase.model(other);
            testCase.Calls = sharedFlightTest.counter();
        end
    end

    methods
        function n = loop(testCase, cfg)
            % Which flight sharedFlight.loop gives for the cfg.
            [log, events] = sharedFlight.loop(cfg, @(c) sharedFlightTest.fly(testCase.Calls, c));
            testCase.assertEqual(events, -log, "both outputs of one flight");
            n = log;
        end

        function n = model(testCase, cfg)
            n = sharedFlight.model(cfg, @(c) sharedFlightTest.fly(testCase.Calls, c));
        end

        function folder = shadow(testCase, name)
            % A copy of one file of the repo, in a folder that goes on top of the path.
            folder = string(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder);
            target = fullfile(folder, name);
            mkdir(fileparts(target));
            copyfile(fullfile(testCase.Root, name), target);
        end
    end

    methods (Static)
        function calls = counter()
            calls = containers.Map("KeyType", "char", "ValueType", "any");
            calls('count') = 0;
        end

        function [log, events] = fly(calls, cfg) %#ok<INUSD>
            calls('count') = calls('count') + 1;
            calls('loaded') = bdIsLoaded("uav_first_flight");
            cache = string(Simulink.fileGenControl("get", "CacheFolder"));
            calls('cache') = cache;
            calls('files') = setdiff({dir(cache).name}, {'.', '..'});
            log = calls('count');
            events = -log;
        end

        function names = classesIn(value)
            % The classes of all values inside value, timeseries and timetables opened as well.
            names = string(class(value));
            if isstruct(value), parts = struct2cell(value(:));
            elseif iscell(value), parts = value;
            elseif isa(value, "timeseries"), parts = {value.Data};
            elseif istabular(value), parts = arrayfun(@(k) value.(k), 1:width(value), "UniformOutput", false);
            else, parts = {};
            end
            for k = 1:numel(parts)
                names = union(names, sharedFlightTest.classesIn(parts{k}));
            end
            names = reshape(names, 1, []);
        end

        function [log, events] = fail() %#ok<STOUT>
            error("sharedFlightTest:bad", "no flight");
        end

        function cfg = cfg()
            cfg = runLoopGoldenTest.externalWrench();
        end
    end

    methods (Test)
        function sameCodeAndConfigFlyOnce(testCase)
            cfg = testCase.cfg();
            testCase.verifyEqual([testCase.loop(cfg), testCase.loop(cfg)], [1 1]);
            testCase.verifyEqual([testCase.model(cfg), testCase.model(cfg)], [2 2]);
            % The same values, written another way: defaults spelled out, fields in another order.
            cfg.mass_factor = 1;
            cfg = orderfields(cfg);
            testCase.verifyEqual([testCase.loop(cfg), testCase.model(cfg)], [1 2]);
        end

        function clearedClassKeepsTheFlight(testCase)
            % MATLAB clears the class when a test file takes tests/ off the path.
            cfg = testCase.cfg();
            testCase.assertEqual([testCase.loop(cfg), testCase.model(cfg)], [1 2]);
            folder = sharedFlight.cache();
            clear sharedFlight
            testCase.verifyEqual([testCase.loop(cfg), testCase.model(cfg)], [1 2]);
            testCase.verifyEqual(sharedFlight.cache(), folder);
            testCase.verifyTrue(isfolder(folder));
        end

        function changedLevelFliesAgain(testCase)
            % A level is an enum member, kept by class and member name.
            cfg = testCase.cfg();
            cfg.environment = environment_params().environment_params;
            testCase.assertEqual([testCase.loop(cfg), testCase.model(cfg)], [1 2]);
            cfg.environment.level.atmosphere = env.AtmosphereModel.isaAltitude;
            testCase.verifyEqual([testCase.loop(cfg), testCase.model(cfg)], [3 4]);
            testCase.verifyEqual([testCase.loop(cfg), testCase.model(cfg)], [3 4], "the same level");
        end

        function keptFlightKeepsNoClassOfSrc(testCase)
            % A kept enum member would keep its class loaded with src/ off the path, and projectTest needs it gone. In the full
            % check Kept holds the real flights of the model as well.
            cfg = testCase.cfg();
            cfg.duration_s = 0.1;
            sharedFlight.loop(cfg, @(c) run_loop(c));
            testCase.model(cfg);
            classes = sharedFlightTest.classesIn({getappdata(groot, "sharedFlight"), testCase.Kept});
            testCase.assertTrue(ismember("double", classes));
            files = arrayfun(@(name) string(which(name)), classes);
            testCase.verifyEmpty(classes(startsWith(files, testCase.Root + filesep) | files == "Not on MATLAB path"));
        end

        function changedConfigFliesAgain(testCase)
            base = testCase.cfg();
            testCase.assertEqual([testCase.loop(base), testCase.model(base)], [1 2]);
            changed = base;
            changed.external_wrench.force_frd_n(2) = base.external_wrench.force_frd_n(2) + eps;   % the last bit
            testCase.verifyEqual([testCase.loop(changed), testCase.model(changed)], [3 4]);
            changed = base;
            changed.flight_sequence.land_speed_m_s = 0.5;
            testCase.verifyEqual([testCase.loop(changed), testCase.model(changed)], [5 6]);
            changed = base;
            changed.gains = struct("MC_ROLLRATE_P", 0.1);   % reaches the flight through k only
            testCase.verifyEqual([testCase.loop(changed), testCase.model(changed)], [7 8]);
            changed = base;
            changed.initial_state(1) = base.initial_state(1) + 1;   % through ic only
            testCase.verifyEqual([testCase.loop(changed), testCase.model(changed)], [9 10]);
            testCase.verifyEqual([testCase.loop(base), testCase.model(base)], [11 12], "only the last flight is kept");
        end

        function changedCodeFliesAgain(testCase)
            cfg = testCase.cfg();
            testCase.assertEqual([testCase.loop(cfg), testCase.model(cfg)], [1 2]);
            % A copy earlier on the path is what MATLAB runs, then an edit of that file, then the file of the repo again.
            folder = testCase.shadow("src/+ctrl/rateControl.m");
            addpath(fullfile(folder, "src"));
            back = onCleanup(@() rmpath(fullfile(folder, "src")));
            testCase.assertEqual(string(which("ctrl.rateControl")), fullfile(folder, "src", "+ctrl", "rateControl.m"));
            testCase.verifyEqual([testCase.loop(cfg), testCase.model(cfg)], [3 4], "another file on the path");
            testCase.verifyEqual([testCase.loop(cfg), testCase.model(cfg)], [3 4]);
            writelines("% edited", fullfile(folder, "src", "+ctrl", "rateControl.m"), "WriteMode", "append");
            testCase.verifyEqual([testCase.loop(cfg), testCase.model(cfg)], [5 6], "the file was edited");
            clear back
            testCase.verifyEqual([testCase.loop(cfg), testCase.model(cfg)], [7 8], "the file of the repo is back");
        end

        function changedParameterFileFliesAgain(testCase)
            % The value is changed in config/, the cfg stays: a copy of config/ next to a copy of firstFlightSetup, which finds
            % config/ from its own place.
            cfg = testCase.cfg();
            testCase.assertEqual([testCase.loop(cfg), testCase.model(cfg)], [1 2]);
            folder = testCase.shadow("src/+models/firstFlightSetup.m");
            copyfile(fullfile(testCase.Root, "config"), fullfile(folder, "config"));
            file = fullfile(folder, "config", "vehicle", "motor_params.m");
            text = string(fileread(file));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(folder, "config", "vehicle")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(folder, "src")));
            testCase.addTeardown(@() clear("motor_params"));
            before = [testCase.loop(cfg), testCase.model(cfg)];
            changed = replace(text, """SIM_GZ_EC_MAX"", 1000", """SIM_GZ_EC_MAX"", 999");
            testCase.assertNotEqual(changed, text);
            writelines(changed, file);
            clear motor_params
            after = [testCase.loop(cfg), testCase.model(cfg)];
            testCase.verifyEqual(after, before + 2);
        end

        function changedDictionaryFliesAgain(testCase)
            cfg = testCase.cfg();
            testCase.assertEqual(testCase.model(cfg), 1);
            folder = string(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder);
            file = fullfile(folder, "model_data.sldd");
            copyfile(which("model_data.sldd"), file);
            % check starts in the root of the repo, and the file in the current folder comes before the path.
            testCase.applyFixture(matlab.unittest.fixtures.WorkingFolderFixture);
            testCase.addTeardown(@() Simulink.data.dictionary.closeAll("model_data.sldd", "-discard"));
            Simulink.data.dictionary.closeAll("model_data.sldd", "-discard");
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(folder));
            testCase.assertEqual(string(which("model_data.sldd")), file);
            testCase.verifyEqual(testCase.model(cfg), 1, "the same entries in another file");
            dictionary = Simulink.data.dictionary.open(file);
            addEntry(getSection(dictionary, "Design Data"), "added_by_the_test", 1);
            testCase.verifyEqual(testCase.model(cfg), 2, "unsaved changes fly on their own");
            testCase.verifyEqual(testCase.model(cfg), 3, "and are not kept");
            saveChanges(dictionary);
            testCase.verifyEqual([testCase.model(cfg), testCase.model(cfg)], [4 4], "one entry more");
            other = string(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder);
            copyfile(file, other);
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(other));
            testCase.verifyEqual([testCase.model(cfg), testCase.model(cfg)], [5 6], "Simulink uses the open one, not that on the path");
        end

        function changedModelInMemoryFliesOnItsOwn(testCase)
            cfg = testCase.cfg();
            testCase.assertEqual(testCase.model(cfg), 1);
            testCase.addTeardown(@() modelEquivalenceTest.close());
            modelEquivalenceTest.close();
            load_system(fullfile(testCase.Root, "models", "uav_first_flight.slx"));
            testCase.verifyEqual(testCase.model(cfg), 1, "loaded, not changed");
            set_param("uav_first_flight", "StopTime", "1");
            testCase.verifyEqual([testCase.model(cfg), testCase.model(cfg)], [2 3]);
            testCase.verifyEqual(string(get_param("uav_first_flight", "StopTime")), "1", "the edit is kept");
            modelEquivalenceTest.close();
            testCase.verifyEqual(testCase.model(cfg), 1);
        end

        function modelFlightStartsCold(testCase)
            % The wall time that modelEquivalenceTest logs counts the compile, whoever asked for the flight first.
            before = Simulink.fileGenControl("getConfig");
            sharedFlight.cache();
            load_system(fullfile(testCase.Root, "models", "uav_first_flight.slx"));
            testCase.addTeardown(@() modelEquivalenceTest.close());
            testCase.model(testCase.cfg());
            testCase.verifyFalse(testCase.Calls('loaded'), "the model is loaded by the flight");
            testCase.verifyEmpty(testCase.Calls('files'), "empty cache folder");
            testCase.verifyEqual(sharedFlight.cache(), testCase.Calls('cache'), "what it compiled is kept for the other tests");
            testCase.verifyEqual(sharedFlight.cache(), sharedFlight.cache());
            after = Simulink.fileGenControl("getConfig");
            testCase.verifyEqual({after.CacheFolder, after.CodeGenFolder}, {before.CacheFolder, before.CodeGenFolder});
        end

        function changedCodeGetsAnotherCacheFolder(testCase)
            first = sharedFlight.cache();
            folder = testCase.shadow("src/+ctrl/rateControl.m");
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(folder, "src")));
            second = sharedFlight.cache();
            testCase.verifyNotEqual(second, first);
            testCase.verifyTrue(isfolder(second));
        end

        function loopGivesWhatRunLoopGives(testCase)
            cfg = testCase.cfg();
            cfg.duration_s = 0.1;
            [log, events] = sharedFlight.loop(cfg, @(c) run_loop(c));
            [expected, expectedEvents] = run_loop(cfg);
            testCase.verifyEqual(log, expected);
            testCase.verifyEqual(events, expectedEvents);
        end

        function failedFlightIsNotKept(testCase)
            bad = @(c) sharedFlightTest.fail();
            testCase.verifyError(@() sharedFlight.loop(testCase.cfg(), bad), "sharedFlightTest:bad");
            testCase.verifyError(@() sharedFlight.loop(testCase.cfg(), bad), "sharedFlightTest:bad");
        end
    end
end
