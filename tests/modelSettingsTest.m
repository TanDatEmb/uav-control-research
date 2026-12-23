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
            set_param(modelSettingsTest.Model, "FastRestart", "off");
            settings_choose(modelSettingsTest.Model, "first_flight", variant_sets().x500_L0);
            modelEquivalenceTest.close();
        end

        function value = selector(part)
            design = getSection(Simulink.data.dictionary.open("model_data.sldd"), "Design Data");
            value = getValue(getEntry(design, char("variant_" + part))).Value;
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

        function theRunIsTheOneOfRunFlight(testCase, set)
            % Bit for bit, the whole log.
            cfg = testCase.flight("trim_hover");
            cfg.levels = variant_sets().(set);
            expected = rmfield(run_flight(cfg, testCase.File), "sim_time_s");
            settings_choose(testCase.Model, "trim_hover", cfg.levels);
            out = sim(testCase.Model, "ReturnWorkspaceOutputs", "on");
            [p, ic] = models.firstFlightSetup(cfg);
            testCase.verifyEqual(flight_log(out, p, ic), expected);
        end

        function aNewLoadStartsAtTheDefault(testCase, again)
            % Closing the model leaves its dictionary open: p and the selectors must still agree afterwards.
            settings_choose(testCase.Model, "trim_hover", variant_sets().x500_L1);
            if again == "reload"
                reload(get_param(testCase.Model, "ModelWorkspace"));
                canvas_values(testCase.Model);
            else
                close_system(testCase.Model, 0);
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
            before = {getVariable(workspace, "p"), getVariable(workspace, "k").Value};
            testCase.verifyError(@() settings_choose(testCase.Model, bad{1}, bad{2}), bad{3});
            testCase.verifyEqual({getVariable(workspace, "p"), getVariable(workspace, "k").Value}, before);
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
        end

        function aRunningModelIsLeftAlone(testCase)
            set_param(testCase.Model, "FastRestart", "on");
            testCase.verifyError(@() settings_choose(testCase.Model, "trim_hover", struct()), "settings_choose:running");
        end
    end
end
