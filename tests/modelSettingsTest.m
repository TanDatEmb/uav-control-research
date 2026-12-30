classdef modelSettingsTest < matlab.unittest.TestCase
    % The block settings of models/uav_first_flight.slx (issue #201): a choice puts p, ic, k and the selectors of the Variant
    % Subsystems into the open model, flies like tools/run_flight.m with the same case and levels, and writes no file.

    properties (Constant)
        Model = "uav_first_flight"
    end

    properties
        File
        Root
    end

    properties (TestParameter)
        set = {"x500_L0", "x500_L1", "x500_L2"}
        again = {"reload", "close and open"}
        flown = struct("L0", {{"trim_hover", "x500_L0"}}, "L1", {{"trim_hover", "x500_L1"}}, "L2", {{"trim_hover", "x500_L2"}}, ...
            "waypoints_custom", {{"first_flight_inertia_110", "custom"}})
        bad = struct("name", {{"no_such_flight", struct(), "settings_choose:name"}}, ...
            "part", {{"trim_hover", struct("wing", 1), "loop:config"}}, ...
            "class", {{"trim_hover", struct("wind", power.BatteryModel.rint), "loop:config"}})
    end

    methods (TestClassSetup)
        function setUp(testCase)
            testCase.Root = string(fileparts(fileparts(mfilename("fullpath"))));
            testCase.File = fullfile(testCase.Root, "models", testCase.Model + ".slx");
            for folder = ["src", "tools", "tests", "config", "config/vehicle", "config/alloc", "config/ctrl", ...
                    "config/estimator", "config/profiles", "config/env", "config/power", "config/scenario"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(testCase.Root, folder)));
            end
            cache = sharedFlight.cache();
            previous = Simulink.fileGenControl("getConfig");
            Simulink.fileGenControl("set", "CacheFolder", cache, "CodeGenFolder", cache);
            testCase.addTeardown(@() Simulink.fileGenControl("set", "CacheFolder", previous.CacheFolder, ...
                "CodeGenFolder", previous.CodeGenFolder));
        end
    end

    methods (TestMethodSetup)
        function freshModel(testCase)
            modelEquivalenceTest.close();
            testCase.addTeardown(@() modelSettingsTest.leave());
            load_system(testCase.File);
        end
    end

    methods (Static)
        function leave()
            % The dictionary holds the selectors of L0 again.
            delete(findall(groot, "Type", "figure", "Tag", "settings"));
            if ~bdIsLoaded(modelSettingsTest.Model), return, end
            closeModel = onCleanup(@() modelEquivalenceTest.close());   % also when a test left a broken canvas
            set_param(modelSettingsTest.Model, "FastRestart", "off");
            settings_choose(modelSettingsTest.Model, "first_flight", variant_sets().x500_L0);
        end

        function value = selector(part)
            design = getSection(Simulink.data.dictionary.open("model_data.sldd"), "Design Data");
            value = getValue(getEntry(design, char("variant_" + part))).Value;
        end

        function log = simulated(log)
            % What the simulation logged, as flight_log returns it: without the fields that run_flight adds from the clock and cfg.
            log = rmfield(log, ["sim_time_s", "p_rotor", "motor_tilt_deg", "motor_tilt_error_deg", "vehicle_name"]);
        end

        function c = flight(name)
            cases = first_flight_cases();
            c = case_config(cases([cases.name] == name));
        end
    end

    methods
        function verifyFollows(testCase, levels)
            % Selector, p and the text of the block tell the same.
            now = settings_now(testCase.Model);
            for part = string(fieldnames(levels))'
                testCase.verifyEqual(now.(part), levels.(part), part + " in p");
                testCase.verifyEqual(testCase.selector(part), levels.(part), part + " selector");
            end
            testCase.verifySubstring(string(get_param(testCase.Model + "/settings", "MaskDisplay")), settings_name(levels));
        end
    end

    methods (Test)
        function everySetArrivesEverywhere(testCase, set)
            levels = variant_sets().(set);
            settings_choose(testCase.Model, "trim_hover", levels);
            testCase.verifyFollows(levels);
            testCase.verifyEqual(settings_name(levels), set);
            [~, flight] = settings_now(testCase.Model);
            testCase.verifyEqual(flight, "trim_hover");
        end

        function everySingleLevelArrives(testCase)
            base = variant_sets().x500_L1;
            for part = setdiff(string(fieldnames(base))', ["motor", "esc"])   % those two change together
                for member = enumeration(class(base.(part)))'
                    levels = base;
                    levels.(part) = member;
                    settings_choose(testCase.Model, "trim_hover", levels);
                    testCase.verifyFollows(levels);
                end
            end
        end

        function theRunIsTheOneOfRunFlight(testCase, flown)
            % Bit for bit, the whole log. Before the choice the model has its default again, so the choice makes the match.
            cfg = testCase.flight(flown{1});
            if flown{2} == "custom"
                cfg.levels = variant_sets().x500_L1;
                cfg.levels.wind = env.WindModel.steady;
                cfg.levels.propeller = propulsion.PropellerModel.gzHover;
            else
                cfg.levels = variant_sets().(flown{2});
            end
            expected = testCase.simulated(run_flight(cfg, testCase.File));
            testCase.verifyFollows(variant_sets().x500_L0);
            [~, flight] = settings_now(testCase.Model);
            testCase.assertEqual(flight, "first_flight");
            settings_choose(testCase.Model, flown{1}, cfg.levels);
            out = sim(testCase.Model, "ReturnWorkspaceOutputs", "on");
            [p, ic] = models.firstFlightSetup(cfg);
            testCase.verifyEqual(flight_log(out, p, ic), expected);
        end

        function aMissionBringsItsLevels(testCase)
            % config/scenario/mission_wind.m names three levels; the others stay as chosen, and Settings shows what is flown.
            chosen = variant_sets().x500_L0;
            text = evalc("settings_choose(testCase.Model, ""mission_wind"", chosen)");
            expected = chosen;
            expected.wind = env.WindModel.dryden;
            expected.propeller = propulsion.PropellerModel.gzFull;
            expected.body_aero = aero.BodyAeroModel.quadraticDrag;
            testCase.verifyFollows(expected);
            testCase.verifySubstring(text, "mission_wind flies with propeller = gzFull");
            % The next flight takes the choice again. The wind of a flight without drag is said to have no effect.
            chosen.wind = env.WindModel.dryden;
            text = evalc("settings_choose(testCase.Model, ""trim_hover"", chosen)");
            testCase.verifyFollows(chosen);
            testCase.verifySubstring(text, "does not act");
            text = evalc("settings_choose(testCase.Model, ""trim_hover"", variant_sets().x500_L1)");
            testCase.verifyEmpty(text);
        end

        function aNewLoadStartsAtTheDefault(testCase, again)
            % Closing the model leaves its dictionary open: p and the selectors must still agree afterwards.
            settings_choose(testCase.Model, "trim_hover", variant_sets().x500_L1);
            if again == "reload"
                reload(get_param(testCase.Model, "ModelWorkspace"));
                canvas_values(testCase.Model);
            else
                close_system(testCase.Model, 0);
                testCase.verifyFalse(Simulink.data.dictionary.open("model_data.sldd").HasUnsavedChanges, "no question when MATLAB ends");
                load_system(testCase.File);
            end
            testCase.verifyFollows(variant_sets().x500_L0);
            [~, flight] = settings_now(testCase.Model);
            testCase.verifyEqual(flight, "first_flight");
            testCase.verifyFalse(Simulink.data.dictionary.open("model_data.sldd").HasUnsavedChanges);
        end

        function noFileChanges(testCase)
            before = fileread(testCase.File);
            saved = dir(fullfile(testCase.Root, "model_data.sldd"));
            settings_choose(testCase.Model, "roll_step", variant_sets().x500_L2);
            testCase.verifyEqual(string(get_param(testCase.Model, "Dirty")), "off");
            testCase.verifyTrue(isequal(fileread(testCase.File), before));
            testCase.verifyEqual(dir(fullfile(testCase.Root, "model_data.sldd")).datenum, saved.datenum);
        end

        function aBadChoiceChangesNothing(testCase, bad)
            workspace = get_param(testCase.Model, "ModelWorkspace");
            state = @() {getVariable(workspace, "p").Value, getVariable(workspace, "p_mode"), getVariable(workspace, "k").Value, getVariable(workspace, "ic").Value, ...
                get_param(testCase.Model, "Dirty")};
            before = state();
            testCase.verifyError(@() settings_choose(testCase.Model, bad{1}, bad{2}), bad{3});
            testCase.verifyEqual(state(), before);
            testCase.verifyFollows(variant_sets().x500_L0);
        end

        function aChoiceThatFailsIsTakenBack(testCase)
            % A missing selector stops it before the first change; a missing gauge stops it after p and the selectors have changed.
            choose = @() settings_choose(testCase.Model, "roll_step", variant_sets().x500_L2);
            dictionary = Simulink.data.dictionary.open("model_data.sldd");
            settings_choose(testCase.Model, "trim_hover", variant_sets().x500_L1);
            workspace = get_param(testCase.Model, "ModelWorkspace");
            state = @() {getVariable(workspace, "p").Value, getVariable(workspace, "p_mode"), getVariable(workspace, "k").Value, getVariable(workspace, "ic").Value, ...
                getVariable(workspace, "chosen_flight"), get_param(testCase.Model, "Dirty")};
            before = state();
            set_param(testCase.Model + "/monitor/height", "Name", "gone");
            set_param(testCase.Model, "Dirty", "off");
            testCase.verifyError(choose, ?MException);
            testCase.verifyEqual(state(), before);
            testCase.verifyFollows(variant_sets().x500_L1);
            set_param(testCase.Model + "/monitor/gone", "Name", "height");
            set_param(testCase.Model, "Dirty", "off");
            testCase.addTeardown(@() discardChanges(dictionary));
            deleteEntry(getSection(dictionary, "Design Data"), "variant_wind");
            testCase.verifyError(choose, ?MException);
            testCase.verifyEqual(state(), before);
            for part = setdiff(string(fieldnames(variant_sets().x500_L1))', "wind")
                testCase.verifyEqual(testCase.selector(part), variant_sets().x500_L1.(part), part + " selector");
            end
        end

        function selectorsFollowPAtTheStart(testCase)
            % p set by hand, then a selector set by hand: both runs fly the level in p, bit for bit like run_flight.
            cfg = testCase.flight("roll_step");
            cfg.levels = struct("propeller", propulsion.PropellerModel.gzFull);
            expected = testCase.simulated(run_flight(cfg, testCase.File));
            testCase.verifyFollows(variant_sets().x500_L0);
            [p, ic, ~, k] = models.firstFlightSetup(cfg);
            workspace = get_param(testCase.Model, "ModelWorkspace");
            assignin(workspace, "p", models.tunable(p));
            assignin(workspace, "p_mode", models.pMode(p));
            assignin(workspace, "ic", models.tunableIc(ic));
            assignin(workspace, "k", models.tunable(k));
            entry = getEntry(getSection(Simulink.data.dictionary.open("model_data.sldd"), "Design Data"), "variant_propeller");
            for byHand = [propulsion.PropellerModel.gzHover, propulsion.PropellerModel.bemt]
                setValue(entry, Simulink.Parameter(byHand));
                out = sim(testCase.Model, "ReturnWorkspaceOutputs", "on");
                testCase.verifyEqual(flight_log(out, p, ic), expected, string(byHand));
                testCase.verifyEqual(testCase.selector("propeller"), propulsion.PropellerModel.gzFull);
            end
            % A selector of one run only (D77 rule 4) still wins when the start has to put the dictionary right first.
            setValue(entry, Simulink.Parameter(propulsion.PropellerModel.bemt));
            other = Simulink.SimulationInput(testCase.Model).setVariable("variant_propeller", Simulink.Parameter(propulsion.PropellerModel.gzHover));
            log = flight_log(sim(other), p, ic);
            testCase.verifyNotEqual(log.state, expected.state, "the selector matters in this flight");
            testCase.verifyEqual(testCase.selector("propeller"), propulsion.PropellerModel.gzFull);
            testCase.verifyEqual(flight_log(sim(other), p, ic), log, "the same run from a dictionary that agrees with p");
        end

        function theDialogFillsInAndHandsOver(testCase)
            fig = settings_dialog(testCase.Model);
            set_ = findall(fig, "Tag", "set");
            wind = findall(fig, "Tag", "wind");
            testCase.verifyEqual(string(set_.Value), "x500_L0");
            set_.Value = "x500_L1";
            set_.ValueChangedFcn([], []);
            wind.Value = 1;   % steady
            wind.ValueChangedFcn([], []);
            testCase.verifyEqual(string(set_.Value), "custom");
            flight = findall(fig, "Tag", "flight");
            flight.Value = "yaw_step";
            ok = findall(fig, "Tag", "ok");
            ok.ButtonPushedFcn([], []);
            testCase.verifyFalse(isvalid(fig));
            levels = variant_sets().x500_L1;
            levels.wind = env.WindModel.steady;
            testCase.verifyFollows(levels);
            [~, flight] = settings_now(testCase.Model);
            testCase.verifyEqual(flight, "yaw_step");
        end

        function onlyTheNewestDialogIsOpenAndCancelChangesNothing(testCase)
            old = settings_dialog(testCase.Model);
            fig = settings_dialog(testCase.Model);
            testCase.verifyFalse(isvalid(old));
            motor = findall(fig, "Tag", "motor");
            motor.Value = 2;
            motor.ValueChangedFcn([], []);
            cancel = findall(fig, "Tag", "cancel");
            cancel.ButtonPushedFcn([], []);
            testCase.verifyFalse(isvalid(fig));
            testCase.verifyFollows(variant_sets().x500_L0);
        end

        function aRunningModelIsLeftAlone(testCase)
            set_param(testCase.Model, "FastRestart", "on");
            testCase.verifyError(@() settings_choose(testCase.Model, "trim_hover", struct()), "settings_choose:running");
            testCase.verifyFollows(variant_sets().x500_L0);
        end
    end
end
