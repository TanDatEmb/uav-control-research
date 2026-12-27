classdef loopLevelsTest < matlab.unittest.TestCase
    % cfg.levels of models.loopSetup (issue #228): the levels of a run without an edit in config/. The oracle is a copy of
    % config/ with the levels written into the parameter files.

    properties (Constant)
        % part, file under config/; the default level is read from tools/variant_sets.m
        Parts = [ ...
            "propeller", "vehicle/rotor_params.m"; "motor", "vehicle/rotor_params.m"; "esc", "vehicle/rotor_params.m"; ...
            "rotor_body", "vehicle/rotor_params.m"; "atmosphere", "env/environment_params.m"; ...
            "wind", "env/environment_params.m"; "body_aero", "vehicle/body_aero_params.m"; "battery", "power/battery_params.m"; ...
            "airmode", "alloc/allocation_params.m"; "esc_status", "vehicle/esc_status_params.m"]
    end

    properties
        Root
        Before   % p, ic and k without cfg.levels
    end

    properties (TestParameter)
        set = {"x500_L0", "x500_L1", "x500_L2"}
        part = {"propeller", "rotor_body", "atmosphere", "wind", "body_aero", "battery"}   % motor and esc change together
        bad = struct("unknownPart", struct("wing", 1), "wrongClass", struct("wind", power.BatteryModel.rint), ...
            "number", struct("wind", 1), "array", struct("wind", [env.WindModel.steady, env.WindModel.dryden]), "none", struct("wind", env.WindModel.empty), ...
            "structArray", struct("wind", {env.WindModel.steady, env.WindModel.dryden}), "notAStruct", "x500_L1", ...
            "motorAlone", struct("motor", propulsion.MotorModel.dcMotor), "escAlone", struct("esc", propulsion.EscModel.governor))
    end

    methods (TestClassSetup)
        function setUp(testCase)
            testCase.Root = string(fileparts(fileparts(mfilename("fullpath"))));
            for folder = ["src", "tools", "tests", "config", "config/vehicle", "config/env", "config/power", "config/alloc"]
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

        function text = written(level)
            % A level as config/ writes it: the enum name, or the number of the PX4 parameter for the airmode (#318).
            text = class(level) + "." + string(level);
            if isa(level, "alloc.Airmode"), text = "p.MC_AIRMODE = " + double(level) + ";"; end
        end

        function forget()
            clear("rotor_params", "environment_params", "body_aero_params", "battery_params", "allocation_params", "esc_status_params");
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
                old = loopLevelsTest.written(default);
                testCase.assertEqual(count(text, old), 1, row(1));
                writelines(replace(text, old, loopLevelsTest.written(levels.(row(1)))), file);
            end
            saved = path;
            back = onCleanup(@() loopLevelsTest.leave(saved));
            entries = string(split(saved, pathsep));
            path(strjoin(entries(~startsWith(entries, fullfile(testCase.Root, ["config", "src"]))), pathsep));
            addpath(fullfile(copy, "src"), fullfile(copy, "config"), fullfile(copy, "config", "vehicle"), ...
                fullfile(copy, "config", "env"), fullfile(copy, "config", "power"), fullfile(copy, "config", "alloc"));
            loopLevelsTest.forget();
            for name = ["models.firstFlightSetup", "rotor_params", "environment_params", "body_aero_params", "battery_params", "allocation_params", ...
                    "esc_status_params"]
                testCase.assertTrue(startsWith(string(which(name)), copy), name + " is read from the copy");
            end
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
            testCase.assertNotEqual(level, variant_sets().x500_L0.(part), "another level");
            cfg = loopLevelsTest.cfg();
            cfg.levels = struct(part, level);
            p = loopLevelsTest.setup(cfg).p;
            owner = dictionary(["propeller", "rotor_body", "atmosphere", "wind", "body_aero", "battery"], ...
                ["propulsion", "propulsion", "environment", "environment", "body_aero_params", "battery_params"]);
            testCase.verifyEqual(p.(owner(part)).level.(part), level);
            p.(owner(part)).level.(part) = variant_sets().x500_L0.(part);
            testCase.verifyEqual(p, testCase.Before.p, "nothing else in p");
        end

        function motorAndEscChangeTogether(testCase)
            cfg = loopLevelsTest.cfg();
            cfg.levels = struct("motor", propulsion.MotorModel.dcMotor, "esc", propulsion.EscModel.governor);
            p = loopLevelsTest.setup(cfg).p;
            testCase.verifyEqual(p.propulsion.level.motor, cfg.levels.motor);
            testCase.verifyEqual(p.propulsion.level.esc, cfg.levels.esc);
            p.propulsion.level.motor = propulsion.MotorModel.gzLag;
            p.propulsion.level.esc = propulsion.EscModel.passThrough;
            testCase.verifyEqual(p, testCase.Before.p, "nothing else in p");
        end

        function airmodeChangesOnlyItsLevel(testCase)
            % Every named set has airmode 0 (#318), so the two tests above never change it.
            levels = variant_sets().x500_L0;
            testCase.assertNotEqual(levels.airmode, alloc.Airmode.rollPitchYaw, "another level");
            levels.airmode = alloc.Airmode.rollPitchYaw;
            cfg = loopLevelsTest.cfg();
            cfg.levels = struct("airmode", levels.airmode);
            actual = loopLevelsTest.setup(cfg);
            testCase.verifyEqual(actual, testCase.fromEditedConfig(levels), "as written into config/");
            p = actual.p;
            testCase.verifyEqual(p.alloc.level.airmode, alloc.Airmode.rollPitchYaw);
            p.alloc.level.airmode = variant_sets().x500_L0.airmode;
            testCase.verifyEqual(p, testCase.Before.p, "nothing else in p");
        end

        function escStatusChangesOnlyItsLevel(testCase)
            % On in every named set (#343). Off, every other parameter, the tunable values and the initial conditions stay.
            levels = variant_sets().x500_L0;
            levels.esc_status = propulsion.EscStatusModel.none;
            cfg = loopLevelsTest.cfg();
            cfg.levels = struct("esc_status", levels.esc_status);
            actual = loopLevelsTest.setup(cfg);
            testCase.verifyEqual(actual, testCase.fromEditedConfig(levels), "as written into config/");
            testCase.verifyEqual(actual.p.esc_status_params.level.esc_status, propulsion.EscStatusModel.none);
            actual.p.esc_status_params.level.esc_status = variant_sets().x500_L0.esc_status;
            testCase.verifyEqual(actual, testCase.Before, "nothing else");
        end

        function noChoiceIsNoChange(testCase)
            cfg = loopLevelsTest.cfg();
            [~, ~, plain] = models.firstFlightSetup(cfg);
            testCase.verifyFalse(isfield(plain, "levels"));
            cfg.levels = struct();
            testCase.verifyEqual(loopLevelsTest.setup(cfg), testCase.Before);
        end

        function theReturnedCfgCanBeUsedAgain(testCase)
            % The levels go into p, not into cfg.environment: another choice starts from config/ again.
            cfg = loopLevelsTest.cfg();
            cfg.levels = variant_sets().x500_L1;
            [~, ~, again] = models.firstFlightSetup(cfg);
            again.levels = struct();
            testCase.verifyEqual(loopLevelsTest.setup(again), testCase.Before);
        end

        function drydenNeedsASeed(testCase)
            cfg = struct("duration_s", 1, "initial_state", [0; 0; -10; 0; 0; 0; 1; 0; 0; 0; 0; 0; 0], "thrust_sp", [0; 0; -0.5], ...
                "attitude_control", true);
            models.firstFlightSetup(cfg);   % steady wind needs none
            cfg.levels = struct("wind", env.WindModel.dryden);
            testCase.verifyError(@() models.firstFlightSetup(cfg), "loop:config");
            cfg.seed = 1;
            testCase.verifyEqual(loopLevelsTest.setup(cfg).p.environment.level.wind, env.WindModel.dryden);
        end

        function everyPartIsCovered(testCase)
            testCase.verifyEqual(sort(loopLevelsTest.Parts(:, 1)), sort(string(fieldnames(variant_sets().x500_L0))));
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
