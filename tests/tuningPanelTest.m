classdef tuningPanelTest < matlab.unittest.TestCase
    % tools/tuning_panel.m, tuning_apply.m and tuning_sets.m without a flight (issue #356): a controller with other parameters, other
    % tabs and another place in k gives its own window from its description alone. The flights are replaced by functions of the test.
    % tests/modelTuningTest.m flies.

    properties (Constant)
        Model = "tuning_panel_test_model"
        Root = string(fileparts(fileparts(mfilename("fullpath"))))
    end

    properties
        Seen = struct("text", {}, "clock", {})   % what the window shows during a flight
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            for folder = ["src", "tools", "config/ctrl", "config/scenario"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(testCase.Root, folder)));
            end
        end
    end

    methods (TestMethodSetup)
        function freshModelAndFolder(testCase)
            testCase.applyFixture(matlab.unittest.fixtures.EnvironmentVariableFixture("UCR_TUNING_DIR", ...
                testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder));
            new_system(testCase.Model);
            testCase.addTeardown(@() close_system(testCase.Model, 0));
            testCase.addTeardown(@() delete(findall(groot, "Type", "figure", "Tag", "tuning")));
            testCase.put(testCase.controller().defaults);
            set_param(testCase.Model, "Dirty", "off");
        end
    end

    methods (Static)
        function click(button)
            button.ButtonPushedFcn(button, []);
        end

        function log = noMission(varargin) %#ok<STOUT>
            error("fake:mission", "no mission here");
        end

        function enter(field, value)
            field.Value = value;
            field.ValueChangedFcn(field, []);
        end

        function pick(list, value)
            before = list.Value;
            list.Value = value;
            list.ValueChangedFcn(list, struct("Value", value, "PreviousValue", before));
        end

        function d = controller()
            % Nothing here has a name or a shape of the PX4 cascade.
            d.name = "Sliding ""mode""";
            d.place = "surface";
            d.defaults = struct("lambda", 2, "eta", 0.5, "layer", 0.1);
            d.sets = struct("label", {"Start values", "Fast"}, "changes", {struct(), struct("lambda", 4)});
            d.check = @(g) assert(g.eta < g.lambda, "fake:params", "eta must be below lambda.");
            d.steps = struct("label", {"Surge", "Heave"}, "unit", {"m", "ft"}, "size", {1, 2}, "max", {3, 9}, "axis", {1, 3}, "kind", "position");
            d.flight = struct();
            d.table = cell2table({"lambda", "Surface", "Slope", "1/s", 0, 10, 0.5, "at once"; ...
                "eta", "Surface", "Reaching", "-", 0, Inf, NaN, "at once"; "layer", "Boundary", "Width", "m", 0, 1, 0.01, "next flight"}, ...
                "VariableNames", ["name", "tab", "group", "unit", "min", "max", "increment", "acts"]);
        end
    end

    methods
        function put(testCase, gains)
            assignin(get_param(testCase.Model, "ModelWorkspace"), "k", models.tunable(struct("surface", gains, "other", 7)));
        end

        function gains = now(testCase)
            gains = get_param(testCase.Model, "ModelWorkspace").getVariable("k").Value.surface;
        end

        function r = flyStep(testCase, ~, ~, step, size, gains)
            testCase.look();
            gains.now = testCase.now();
            for tag = ["fly", "fly_mission", "save", "undo", "defaults", "quality"]   % clicks that waited for a drawnow
                tuningPanelTest.click(findall(groot, "Tag", tag));
            end
            tuningPanelTest.enter(findall(groot, "Tag", "field_lambda"), 9);
            tuningPanelTest.pick(findall(groot, "Tag", "step"), "Heave");
            testCase.verifyEqual(string(findall(groot, "Tag", "step").Value), step.label);
            testCase.verifyEqual(testCase.now(), gains.now, "nothing changes during a flight");
            tuning_progress("flying");
            testCase.look();
            t = (-0.5:0.1:3)';
            r = struct("time_s", t, "command", size * (t >= 0), "response", gains.lambda * (t >= 0), "unit", step.unit, ...
                "rise_s", gains.lambda, "overshoot_pct", 3, "settle_s", Inf, "wait_s", 0, "log", struct());
        end

        function log = closeWindow(~, varargin) %#ok<STOUT>
            delete(findall(groot, "Type", "figure", "Tag", "tuning"));
            error("fake:closed", "the window was closed");
        end

        function look(testCase)
            fig = findall(groot, "Type", "figure", "Tag", "tuning");
            status = findall(fig, "Tag", "status");
            clock = findall(fig, "Tag", "clock");
            testCase.Seen(end + 1) = struct("text", string(status.Text), "clock", clock.Data);
        end

        function [fig, get] = open(testCase)
            fly = struct("step", @testCase.flyStep, "mission", @tuningPanelTest.noMission);
            fig = tuning_panel(testCase.Model, testCase.controller(), fly);
            get = @(tag) findall(fig, "Tag", tag);
        end
    end

    methods (Test)
        function theWindowComesFromTheDescription(testCase)
            [fig, get] = testCase.open();
            d = testCase.controller();
            testCase.verifyEqual(string(fig.Name), d.name + " tuning");
            testCase.verifyEqual(sort(string({findall(fig, "Type", "uitab").Title})), ["Boundary", "Surface"]);
            for i = 1:height(d.table)
                field = get("field_" + d.table.name(i));
                testCase.verifyEqual(field.Value, d.defaults.(d.table.name(i)));
                testCase.verifyEqual(field.Limits, [d.table.min(i), d.table.max(i)]);
            end
            testCase.verifyEqual(string(get("step").Items), ["Surge", "Heave"]);
            testCase.verifyEqual(string(get("set").Items), ["Start values", "Fast", "Own values"]);
            testCase.verifyNotEmpty(findall(fig, "Type", "uilabel", "Text", "m (next flight)"));
            tuningPanelTest.pick(get("step"), "Heave");
            testCase.verifyEqual(get("size").Value, 2);
            testCase.verifyEqual(get("size").Limits, [0 9]);
        end

        function thePanelNamesNoParameter(testCase)
            code = fileread(fullfile(testCase.Root, "tools", "tuning_panel.m"));
            for name = [px4_tuning().table.name', "PX4 PID"]
                testCase.verifyEmpty(strfind(code, name), name);
            end
        end

        function aChangeGoesIntoTheModelAndBack(testCase)
            [~, get] = testCase.open();
            tuningPanelTest.enter(get("field_lambda"), 3.25);   % a typed value is not rounded
            testCase.verifyEqual(testCase.now().lambda, 3.25);
            testCase.verifyEqual(string(get("set").Value), "Own values");
            testCase.verifySubstring(string(get("count").Text), "1 of 3");
            slider = get("slider_lambda");
            slider.Value = 5.13;
            slider.ValueChangedFcn(slider, []);         % a slider moves in steps of the parameter
            testCase.verifyEqual(testCase.now().lambda, 5);
            tuningPanelTest.click(get("undo"));
            testCase.verifyEqual(testCase.now().lambda, 3.25);
            tuningPanelTest.click(get("undo"));
            testCase.verifyEqual(testCase.now(), testCase.controller().defaults);
            testCase.verifyEqual(string(get("undo").Enable), "off");
            tuningPanelTest.pick(get("set"), "Fast");
            testCase.verifyEqual(testCase.now().lambda, 4);
            tuningPanelTest.click(get("defaults"));
            testCase.verifyEqual(testCase.now(), testCase.controller().defaults);
            testCase.verifyEqual(string(get("set").Value), "Start values");
            k = get_param(testCase.Model, "ModelWorkspace").getVariable("k");
            testCase.verifyEqual(k.Value.other, 7, "the rest of k stays");
            testCase.verifyEqual(string(k.CoderInfo.StorageClass), string(models.tunable(1).CoderInfo.StorageClass));
            testCase.verifyEqual(string(get_param(testCase.Model, "Dirty")), "off");
        end

        function aRefusedValueChangesNothing(testCase)
            [~, get] = testCase.open();
            tuningPanelTest.enter(get("field_eta"), 6);
            testCase.verifyEqual(testCase.now(), testCase.controller().defaults);
            testCase.verifyEqual(get("field_eta").Value, 0.5);
            testCase.verifyEqual(string(get("status").Text), "eta must be below lambda.");
            d = testCase.controller();
            for bad = {11, -1, NaN, Inf, [1 2], 1i, single(1), "2"}
                testCase.verifyError(@() tuning_apply(testCase.Model, d, struct("lambda", bad{1})), "tuning:limit");
            end
            testCase.verifyError(@() tuning_apply(testCase.Model, d, struct("mu", 1)), "tuning:name");
            testCase.verifyEqual(testCase.now(), d.defaults);
        end

        function aChangeFromElsewhereIsSeenAndKept(testCase)
            % A slider of the monitor page, or Settings, writes into the same k.
            [~, get] = testCase.open();
            changed = testCase.controller().defaults;
            changed.layer = 0.3;
            testCase.put(changed);
            tuningPanelTest.enter(get("field_lambda"), 3);
            changed.lambda = 3;
            testCase.verifyEqual(testCase.now(), changed);
            testCase.verifyEqual(get("field_layer").Value, 0.3);
            tuningPanelTest.click(get("undo"));
            changed.lambda = 2;
            testCase.verifyEqual(testCase.now(), changed, "undo takes back the last change only");
        end

        function aStepShowsWhatHappensAndThenTheResult(testCase)
            [fig, get] = testCase.open();
            tuningPanelTest.click(get("fly"));
            testCase.assertNumElements(testCase.Seen, 2);
            testCase.verifySubstring(testCase.Seen(1).text, "Preparing the model");
            testCase.verifySubstring(testCase.Seen(2).text, "Flying");
            testCase.verifyEqual([testCase.Seen.clock], [true true], "the clock runs");
            testCase.verifyFalse(get("clock").Data);
            testCase.verifySubstring(string(get("status").Text), "Step flown");
            testCase.verifyEqual(string(get("quality").Enable), "on");
            testCase.verifyEqual(string(get("metrics").Data), ["2.00 s", "3.0 %", "-"; "-", "-", "-"]);
            tuningPanelTest.enter(get("field_lambda"), 3);
            tuningPanelTest.click(get("fly"));
            testCase.verifyEqual(string(get("metrics").Data), ["3.00 s", "3.0 %", "-"; "2.00 s", "3.0 %", "-"]);
            lines = findall(findall(fig, "Type", "axes"), "Type", "line");
            testCase.verifyEqual(sort(string({lines.DisplayName})), ["command", "previous flight", "this flight"]);
            testCase.verifyEqual(string(get("fly").Enable), "on");
        end

        function aFailedFlightLeavesTheWindowUsable(testCase)
            [~, get] = testCase.open();
            tags = ["fly", "fly_mission", "quality", "save", "undo", "defaults", "step", "size", "mission"];
            states = @() arrayfun(@(tag) string(get(tag).Enable), tags);
            before = states();
            tuningPanelTest.click(get("fly_mission"));
            testCase.verifyEqual(string(get("status").Text), "no mission here");
            testCase.verifyFalse(get("clock").Data);
            testCase.verifyEqual(states(), before, "every control is as before the flight");
            tuningPanelTest.enter(get("field_lambda"), 3);
            testCase.verifyEqual(testCase.now().lambda, 3);
        end

        function aWindowClosedDuringAFlightRaisesNothing(testCase)
            fly = struct("step", @testCase.closeWindow, "mission", @testCase.closeWindow);
            for tag = ["fly", "fly_mission"]
                fig = tuning_panel(testCase.Model, testCase.controller(), fly);
                button = findall(fig, "Tag", tag);
                testCase.verifyWarningFree(@() tuningPanelTest.click(button));   % an error in onCleanup is only a warning
                testCase.verifyFalse(isvalid(fig));
            end
        end

        function aClosedModelIsSaid(testCase)
            [~, get] = testCase.open();
            close_system(testCase.Model, 0);
            testCase.addTeardown(@() new_system(testCase.Model));   % for the teardown that closes it
            tuningPanelTest.click(get("fly"));
            testCase.verifySubstring(string(get("status").Text), "is closed");
        end

        function aSavedSetComesBackBitForBit(testCase)
            [~, get] = testCase.open();
            d = testCase.controller();
            gains = struct("lambda", 10 / 3, "eta", 0.1 + 0.2, "layer", pi / 1e5);
            tuning_apply(testCase.Model, d, gains);
            label = get("label");
            label.Value = "My set, v1.0";
            tuningPanelTest.click(get("save"));
            testCase.verifyEqual(tuning_sets(d, "list"), "My set, v1.0");
            tuningPanelTest.click(get("defaults"));
            tuningPanelTest.pick(get("set"), "My set, v1.0");
            testCase.verifyTrue(isequal(testCase.now(), gains));
            other = px4_tuning();
            testCase.verifyEmpty(tuning_sets(other, "list"), "not offered for another controller");
            testCase.verifyError(@() tuning_sets(other, "load", "My set, v1.0"), "tuning:file");
        end

        function badSetsAreRefused(testCase)
            d = testCase.controller();
            save = @(label, gains) tuning_sets(d, "save", label, gains);
            testCase.verifyError(@() save("Fast", d.defaults), "tuning:label");
            testCase.verifyError(@() save("../x", d.defaults), "tuning:label");
            testCase.verifyError(@() save("", d.defaults), "tuning:label");
            testCase.verifyError(@() save(["a", "b"], d.defaults), "tuning:label");
            testCase.verifyError(@() save("a", struct()), "tuning:name");
            testCase.verifyError(@() save("a", struct("mu", 1)), "tuning:name");
            for bad = {NaN, Inf, [1 2], 1i, "2"}
                testCase.verifyError(@() save("a", struct("lambda", bad{1})), "tuning:limit");
            end
            testCase.verifyError(@() tuning_sets(d, "load", "a"), "tuning:file");
            testCase.verifyError(@() tuning_sets(d, "remove"), "tuning:action");
            folder = string(getenv("UCR_TUNING_DIR"));
            for text = ["{", "{""controller"": null, ""values"": {""lambda"": 1}}", "[1, 2]"]
                writelines(text, fullfile(folder, "a.json"));
                testCase.verifyError(@() tuning_sets(d, "load", "a"), "tuning:file");
                testCase.verifyEmpty(tuning_sets(d, "list"));
            end
        end

        function thePx4TableHoldsEveryParameter(testCase)
            d = px4_tuning();
            gains = px4_default_gains().px4_default_gains;
            testCase.verifyEqual(sort(d.table.name), sort(string(fieldnames(gains))));
            testCase.verifyEqual(d.defaults, gains);
            values = cellfun(@(n) gains.(n), cellstr(d.table.name));
            testCase.verifyTrue(all(values >= d.table.min & values <= d.table.max));
            testCase.verifyTrue(all(ismember(d.table.acts, ["at once", "next flight", "not read"])));
            testCase.verifyEqual(d.sets(2).changes, tuned_gains_lag_35ms().tuned_gains_lag_35ms);
            for set = d.sets
                gains = d.defaults;
                for name = string(fieldnames(set.changes))', gains.(name) = set.changes.(name); end
                values = cellfun(@(n) gains.(n), cellstr(d.table.name));
                testCase.verifyTrue(all(values >= d.table.min & values <= d.table.max), set.label);
                gains.MPC_THR_HOVER = 0.5;   % k of the model has it from the profile
                d.check(gains);
            end
            for bad = {"MPC_XY_VEL_MAX", 0; "MPC_VELD_LP", 0; "MPC_THR_MAX", 0.01; "COM_DISARM_LAND", 1e12}'
                wrong = gains;
                wrong.(bad{1}) = bad{2};
                testCase.verifyError(@() d.check(wrong), ?MException, bad{1});
            end
        end
    end
end
