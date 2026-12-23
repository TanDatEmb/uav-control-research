classdef loopLevelsTest < matlab.unittest.TestCase
    % cfg.levels of models.loopSetup (issue #228): the levels of a run without an edit in config/. The oracle is a copy of
    % config/ with the levels written into the parameter files.

    properties (Constant)
        % part, file under config/, enum class; the default level is read from tools/variant_sets.m
        Parts = [ ...
            "propeller", "vehicle/rotor_params.m"; "motor", "vehicle/rotor_params.m"; "esc", "vehicle/rotor_params.m"; ...
            "rotor_body", "vehicle/rotor_params.m"; "atmosphere", "env/environment_params.m"; ...
            "wind", "env/environment_params.m"; "body_aero", "vehicle/body_aero_params.m"; "battery", "power/battery_params.m"]
    end

    properties
        Root
        Before   % p, ic and k without cfg.levels
    end

    properties (TestParameter)
        set = {"x500_L0", "x500_L1", "x500_L2"}
        part = {"propeller", "rotor_body", "atmosphere", "wind", "body_aero", "battery"}   % motor and esc change together
        bad = struct("unknownPart", struct("wing", 1), "wrongClass", struct("wind", power.BatteryModel.rint), ...
            "number", struct("wind", 1), "array", struct("wind", [env.WindModel.steady, env.WindModel.dryden]), "notAStruct", "x500_L1")
    end

    methods (TestClassSetup)
        function setUp(testCase)
            testCase.Root = string(fileparts(fileparts(mfilename("fullpath"))));
            for folder = ["src", "tools", "tests", "config", "config/vehicle", "config/env", "config/power"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(testCase.Root, folder)));
            end
            testCase.Before = loopLevelsTest.setup(loopLevelsTest.cfg());
        end
    end

    methods (Static)
        function cfg = cfg()
            cfg = runLoopGoldenTest.firstFlight();
        end

        function all = setup(cfg)
            all = struct();
            [all.p, all.ic, ~, all.k] = models.firstFlightSetup(cfg);
        end

        function forget()
            clear("rotor_params", "environment_params", "body_aero_params", "battery_params", "firstFlightSetup");
        end
    end

    methods
        function all = fromEditedConfig(testCase, levels)
            % models.firstFlightSetup finds config/ from its own place, so a copy of it reads the copied config/.
            copy = string(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder);
            copyfile(fullfile(testCase.Root, "config"), fullfile(copy, "config"));
            copyfile(fullfile(testCase.Root, "src"), fullfile(copy, "src"));
            for row = loopLevelsTest.Parts'
                file = fullfile(copy, "config", row(2));
                default = variant_sets().x500_L0.(row(1));
                text = string(fileread(file));
                old = class(default) + "." + string(default);
                testCase.assertEqual(count(text, old), 1, row(1));
                writelines(replace(text, old, class(default) + "." + string(levels.(row(1)))), file);
            end
            saved = path;
            back = onCleanup(@() loopLevelsTest.leave(saved));
            rmpath(fullfile(testCase.Root, "src"));
            addpath(fullfile(copy, "src"));
            loopLevelsTest.forget();
            testCase.assertTrue(startsWith(string(which("models.firstFlightSetup")), copy), "the copy is read");
            all = loopLevelsTest.setup(loopLevelsTest.cfg());
        end
    end

    methods (Static)
        function leave(saved)
            path(saved);
            loopLevelsTest.forget();
        end
    end

    methods (Test)
        function sameAsWrittenIntoConfig(testCase, set)
            levels = variant_sets().(set);
            cfg = loopLevelsTest.cfg();
            cfg.levels = levels;
            actual = loopLevelsTest.setup(cfg);
            testCase.verifyEqual(actual, testCase.fromEditedConfig(levels));
            testCase.verifyEqual(isequaln(actual, testCase.Before), set == "x500_L0", "another set gives another setup");
        end

        function onePartChangesOnlyItsLevel(testCase, part)
            level = variant_sets().x500_L1.(part);
            cfg = loopLevelsTest.cfg();
            cfg.levels = struct(part, level);
            p = loopLevelsTest.setup(cfg).p;
            owner = dictionary(["propeller", "rotor_body", "atmosphere", "wind", "body_aero", "battery"], ...
                ["propulsion", "propulsion", "environment", "environment", "body_aero_params", "battery_params"]);
            testCase.verifyEqual(p.(owner(part)).level.(part), level);
            p.(owner(part)).level.(part) = variant_sets().x500_L0.(part);
            testCase.verifyEqual(p, testCase.Before.p, "nothing else in p");
        end

        function anEnvironmentOfTheCfgKeepsItsValues(testCase)
            cfg = loopLevelsTest.cfg();
            cfg.environment = environment_params().environment_params;
            cfg.environment.wind_ned_m_s = [3; -1; 0];
            cfg.levels = struct("wind", env.WindModel.dryden);
            p = loopLevelsTest.setup(cfg).p;
            testCase.verifyEqual(p.environment.wind_ned_m_s, [3; -1; 0]);
            testCase.verifyEqual(p.environment.level.wind, env.WindModel.dryden);
            testCase.verifyEqual(p.environment.level.atmosphere, env.AtmosphereModel.isaSeaLevel);
        end

        function aWrongLevelIsRejected(testCase, bad)
            cfg = loopLevelsTest.cfg();
            cfg.levels = bad;
            testCase.verifyError(@() models.firstFlightSetup(cfg), "loop:config");
        end
    end
end
