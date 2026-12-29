classdef dashboardPanelTest < matlab.unittest.TestCase
    % Dashboard panel of models/uav_first_flight.slx (issue #98, ADR-0006 D79): sliders on scalars of k, lamps on logged flags.
    % A run with a moved slider equals a run whose k has the same value, bit for bit: same code, same input.
    % Needs the project open (bus types and selectors from model_data.sldd).

    properties (Constant)
        Model = "uav_first_flight"
    end

    properties
        File
        Panel
    end

    methods (TestClassSetup)
        function setUp(testCase)
            root = string(fileparts(fileparts(mfilename("fullpath"))));
            testCase.File = fullfile(root, "models", testCase.Model + ".slx");
            for folder = ["src", "tools", "tests", "config", "config/vehicle", "config/alloc", "config/ctrl", ...
                    "config/estimator", "config/profiles", "config/env", "config/power", "config/scenario"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
            cache = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            previous = Simulink.fileGenControl("getConfig");
            Simulink.fileGenControl("set", "CacheFolder", cache.Folder, "CodeGenFolder", cache.Folder);
            testCase.addTeardown(@() Simulink.fileGenControl("set", "CacheFolder", previous.CacheFolder, ...
                "CodeGenFolder", previous.CodeGenFolder));
            testCase.Panel = monitor_panel();
        end
    end

    methods (TestMethodSetup)
        function freshModel(testCase)
            modelEquivalenceTest.close();
            load_system(testCase.File);
            testCase.addTeardown(@() modelEquivalenceTest.close());
        end
    end

    methods
        function k = k(testCase)
            k = getVariable(get_param(testCase.Model, "ModelWorkspace"), "k").Value;
        end

        function useSetup(testCase, cfg)
            % cfg in the model workspace, as a user who tunes the open model has it.
            [p, ic, ~, k] = models.firstFlightSetup(cfg);
            workspace = get_param(testCase.Model, "ModelWorkspace");
            assignin(workspace, "p", models.tunable(p));
            assignin(workspace, "p_mode", models.pMode(p));
            assignin(workspace, "ic", models.tunableIc(ic));
            assignin(workspace, "k", models.tunable(k));
        end

        function names = boundSliders(testCase)
            names = sort(testCase.Panel.sliders(:, 1));
            names = names(arrayfun(@(n) ~isempty(get_param(testCase.Model + "/monitor/" + n, "Binding")), names));
        end

        function values = binding(testCase, slider)
            b = get_param(testCase.Model + "/monitor/" + slider, "Binding");
            values = [string(b.BlockPath.getBlock(1)), b.VarName, b.WksType, b.Label];
        end

        function move(testCase, slider, value)
            set_param(testCase.Model + "/monitor/" + slider, "Value", char(string(value)));   % as the mouse does
        end
    end

    methods (Static)
        function names = offsets()
            names = ["down_offset_m"; "north_offset_m"];
        end

        function y = state(out)
            y = out.logsout.get("x_k").Values.Data;
        end

        function yes = fails(in)
            yes = false;
            try
                sim_flight(in);
            catch
                yes = true;
            end
        end

        function yes = ended(run)
            yes = ismember(string(run.Status), ["inactive", "stopped"]);
        end

        function finish(run)
            if ~dashboardPanelTest.ended(run), stop(run); end
        end
    end

    methods (Test)
        function slidersMoveTheirOwnValueOnly(testCase)
            % The expected element of k is written here a second time, not read from the panel.
            expectedAt = dictionary( ...
                ["MC_ROLLRATE_P", "MC_PITCHRATE_P", "MC_YAWRATE_P", "MC_ROLL_P", "MC_PITCH_P", "MC_YAW_P"], ...
                {{"k.gains.MC_ROLLRATE_P", 1}, {"k.gains.MC_PITCHRATE_P", 1}, {"k.gains.MC_YAWRATE_P", 1}, ...
                {"k.gains.MC_ROLL_P", 1}, {"k.gains.MC_PITCH_P", 1}, {"k.gains.MC_YAW_P", 1}});
            expectedAt("north_offset_m") = {{"k.flight_sequence.offset_m", sub2ind([3 3], 1, 2)}};   % second waypoint, north
            expectedAt("down_offset_m") = {{"k.flight_sequence.offset_m", sub2ind([3 3], 3, 2)}};
            expectedAt("force_forward_n") = {{"k.external_wrench.force_frd_n", 1}};
            testCase.assertEqual(sort(testCase.Panel.sliders(:, 1)), sort(keys(expectedAt)));
            set_param(testCase.Model, "SimulationCommand", "update");   % without it only the first move of a slider acts
            base = modelTunableTest.leaves(testCase.k(), "k");
            for row = testCase.Panel.sliders'
                at = expectedAt{row(1)}{1};
                index = expectedAt{row(1)}{2};
                default = base{at}(index);
                limits = get_param(testCase.Model + "/monitor/" + row(1), "Limits");   % as saved in the model: min, tick, max
                limits = limits([1 3]);
                testCase.verifyEqual(limits(:), double(row(3:4)), row(1) + " limits");
                limits = limits(:);
                testCase.verifyGreaterThanOrEqual(default, limits(1), row(1) + " lower limit");
                testCase.verifyLessThanOrEqual(default, limits(2), row(1) + " upper limit");
                candidates = double(string([3 1; 1 3] * limits / 4));   % the numbers that their texts give
                [~, far] = max(abs(candidates - default));
                expected = base;
                array = expected{at};
                array(index) = candidates(far);
                expected{at} = array;
                testCase.assertNotEqual(expected, base, row(1) + " has another value");
                testCase.move(row(1), candidates(far));
                testCase.verifyEqual(modelTunableTest.leaves(testCase.k(), "k"), expected, row(1));
                testCase.move(row(1), default);
                testCase.verifyEqual(modelTunableTest.leaves(testCase.k(), "k"), base, row(1) + " back");
            end
        end

        function everyDashboardBlockIsBoundToABlockThatExists(testCase)
            % A binding keeps the old path when its block moves, and the control then goes dead without an error (#245).
            blocks = string(find_system(testCase.Model, "LookUnderMasks", "all", "MatchFilter", @Simulink.match.allVariants, "Type", "Block"));
            bound = strings(0, 1);
            for block = blocks'
                if ~isfield(get_param(block, "ObjectParameters"), "Binding"), continue, end
                sources = get_param(block, "Binding");
                if ~iscell(sources), sources = {sources}; end
                for source = reshape(sources(~cellfun(@isempty, sources)), 1, [])
                    path = string(source{1}.BlockPath.getBlock(1));
                    testCase.verifyTrue(ismember(path, blocks), block + " is bound to " + path);
                    bound(end + 1, 1) = extractAfter(block, testCase.Model + "/"); %#ok<AGROW>
                end
            end
            expected = "monitor/" + [testCase.Panel.sliders(:, 1); testCase.Panel.lamps(:, 1); "armed"];
            testCase.verifyEmpty(setdiff(expected, bound), "no binding found");
            for row = testCase.Panel.sliders'
                source = get_param(testCase.Model + "/monitor/" + row(1), "Binding");
                testCase.verifyEqual(string(source.BlockPath.getBlock(1)), testCase.Model + "/" + row(5), row(1));
            end
        end

        function theArmedLampReadsTheReadout(testCase)
            % armed is a value of the monitor, not a logged flag: viz.flightReadout is tested in tests/vizReadoutTest.m.
            b = testCase.Model + "/monitor/armed";
            source = get_param(b, "Binding");
            testCase.verifyEqual(string(source.BlockPath.getBlock(1)), testCase.Model + "/monitor/signals/flight_readout");
            testCase.verifyEqual(double(source.OutputPortIndex), 19, "place of armed in the readout");
            colours = get_param(b, "StateColors");
            testCase.verifyEqual(sort([colours.Value]), [0 1]);
            testCase.verifyNotEqual(colours(1).Color, colours(2).Color);
        end

        function theMotorLampsReadTheReadout(testCase)
            % One lamp per motor: 2 at the maximum of the command, -2 at the minimum, 0 between (alloc.saturationState).
            for i = 1:4
                b = testCase.Model + "/monitor/motor_" + i + "_limit";
                source = get_param(b, "Binding");
                testCase.verifyEqual(string(source.BlockPath.getBlock(1)), testCase.Model + "/monitor/signals/flight_readout");
                testCase.verifyEqual(double(source.OutputPortIndex), 21 + i, "place of the motor in the readout");
                colours = get_param(b, "StateColors");
                testCase.assertEqual([colours.Value], [-2 0 2]);
                rgb = vertcat(colours.Color);
                testCase.verifyGreaterThan(rgb(1, 3), rgb(1, 1), "blue at the minimum");
                testCase.verifyEqual(rgb(2, :), rgb(2, 1) * [1 1 1], "AbsTol", 1e-12, "grey between the limits");
                testCase.verifyGreaterThan(rgb(3, 1), rgb(3, 3), "red at the maximum");
            end
        end

        function lampsShowLoggedFlags(testCase)
            testCase.assertEqual(sort(testCase.Panel.lamps(:, 1)), "in_contact");
            out = sim(flight_input(modelTunableTest.air(), testCase.File));
            for row = testCase.Panel.lamps'
                colours = get_param(testCase.Model + "/monitor/" + row(1), "StateColors");
                testCase.verifyEqual(sort([colours.Value]), [0 1], row(1) + " has a colour for 0 and for 1");
                testCase.verifyNotEqual(colours(1).Color, colours(2).Color, row(1));
                binding = get_param(testCase.Model + "/monitor/" + row(1), "Binding");
                testCase.verifyEqual(string(binding.BlockPath.getBlock(1)), testCase.Model + "/" + row(2));
                testCase.verifyEqual(double(binding.OutputPortIndex), double(row(3)));
                port = get_param(testCase.Model + "/" + row(2), "PortHandles").Outport(double(row(3)));
                testCase.verifyEqual(string(get_param(port, "DataLoggingName")), row(1), "the lamp has the name of its signal");
                flag = out.logsout.get(char(row(1))).Values;
                testCase.verifyEqual(numel(flag.Data), numel(flag.Time), row(1) + " is a scalar");
                testCase.verifyTrue(all(ismember(double(flag.Data(:)), [0 1])), row(1) + " is 0 or 1");
                testCase.verifyGreaterThan(min(diff(flag.Time)), 1.9e-3, row(1) + " is not a 4 kHz signal");
            end
        end

        function aFlightWithoutWaypointsRunsWithoutALostSlider(testCase)
            % Run as the button does it, not through a run tool that turns the warning off (#330). In a window the same loss is
            % the error "Unable to evaluate expression 'k.flight_sequence.offset_m(3,2)'".
            previous = warning("on", "SimulinkHMI:errors:NonExistantBoundVariable");
            testCase.addTeardown(@() warning(previous));
            testCase.useSetup(modelTunableTest.air());
            testCase.verifyWarningFree(@() sim(testCase.Model, "StopTime", "0.02"));
            testCase.verifyEqual(testCase.boundSliders(), setdiff(testCase.Panel.sliders(:, 1), testCase.offsets()));
            % With waypoints again both sliders act again, from the first start on.
            testCase.useSetup(modelSettingsTest.flight("first_flight"));
            testCase.verifyWarningFree(@() sim(testCase.Model, "StopTime", "0.02"));
            testCase.verifyEqual(testCase.boundSliders(), sort(testCase.Panel.sliders(:, 1)));
            for value = [-3 -4]
                testCase.move("down_offset_m", value);
                testCase.verifyEqual(testCase.k().flight_sequence.offset_m(3, 2), value);
            end
            for value = [4 1]
                testCase.move("north_offset_m", value);
                testCase.verifyEqual(testCase.k().flight_sequence.offset_m(1, 2), value);
            end
            testCase.useSetup(modelTunableTest.air());
            testCase.verifyWarningFree(@() sim(testCase.Model, "StopTime", "0.02"), "once more, from the new binding");
            % A mission has a flight sequence, but no waypoints in it.
            testCase.useSetup(modelSettingsTest.flight("first_flight"));
            testCase.verifyWarningFree(@() sim(testCase.Model, "StopTime", "0.02"));
            testCase.useSetup(mission_config(mission_step_responses()));
            testCase.verifyWarningFree(@() sim(testCase.Model, "StopTime", "0.02"), "mission");
            testCase.verifyEqual(testCase.boundSliders(), setdiff(testCase.Panel.sliders(:, 1), testCase.offsets()), "mission");
        end

        function everySliderIsBoundExactlyWhenTheFlightHasItsValue(testCase)
            % All flights of Settings, in turn: from the ground, in the air, and missions (a flight sequence without offset_m).
            before = arrayfun(@(b) {testCase.binding(b)}, testCase.offsets());
            levels = settings_now(testCase.Model);
            for name = [first_flight_cases().name, mission_names()]
                settings_choose(testCase.Model, name, levels);
                k = testCase.k();
                gone = testCase.offsets();
                if isfield(k, "flight_sequence") && isfield(k.flight_sequence, "offset_m"), gone = strings(0, 1); end
                testCase.verifyEqual(testCase.boundSliders(), setdiff(testCase.Panel.sliders(:, 1), gone), name);
                testCase.verifyEqual(string(get_param(testCase.Model, "Dirty")), "off", name);
            end
            settings_choose(testCase.Model, "first_flight", levels);
            testCase.verifyEqual(arrayfun(@(b) {testCase.binding(b)}, testCase.offsets()), before, "bound as in the file");
            set_param(testCase.Model, "SimulationCommand", "update");
            for value = [-3 -4 -2]
                testCase.move("down_offset_m", value);
                testCase.verifyEqual(testCase.k().flight_sequence.offset_m(3, 2), value, "slider at " + value);
            end
        end

        function aRunToolLeavesTheSlidersOfTheOpenModel(testCase)
            % The open model has waypoints, the run tool flies without, and the other way round.
            all = sort(testCase.Panel.sliders(:, 1));
            sim_flight(flight_input(modelTunableTest.air(), testCase.File).setModelParameter("StopTime", "0.02"));
            testCase.verifyEqual(testCase.boundSliders(), all);
            testCase.verifyEqual(string(get_param(testCase.Model, "Dirty")), "off");
            testCase.move("down_offset_m", -5);
            testCase.verifyEqual(testCase.k().flight_sequence.offset_m(3, 2), -5, "the first move, without an update");
            set_param(testCase.Model, "SimulationCommand", "update");
            for value = [-3 -4 -2]
                testCase.move("down_offset_m", value);
                testCase.verifyEqual(testCase.k().flight_sequence.offset_m(3, 2), value);
            end
            failed = flight_input(modelTunableTest.air(), testCase.File).setModelParameter("StopTime", "-1");
            testCase.assertTrue(testCase.fails(failed));
            testCase.verifyEqual(testCase.boundSliders(), all, "after a failed run");
            in = flight_input(modelSettingsTest.flight("first_flight"), testCase.File).setModelParameter("StopTime", "0.02");
            settings_choose(testCase.Model, "trim_hover", settings_now(testCase.Model));
            sim_flight(in);
            testCase.verifyEqual(testCase.boundSliders(), setdiff(all, testCase.offsets()));
        end

        function movedSliderEqualsARunWithThatK(testCase)
            % A gain and an element of an array, without and with Fast Restart.
            cfg = modelTunableTest.air();
            changed = cfg;
            changed.gains.MC_ROLL_P = 9;
            changed.external_wrench = struct("force_frd_n", [4; 0; 0], "torque_frd_nm", zeros(3, 1));
            [~, ~, ic] = flight_input(cfg, testCase.File);
            in = flight_input(changed, testCase.File);   % with the ic of cfg: ic does not follow a slider
            expected = testCase.state(sim(in.setVariable("ic", models.tunableIc(ic), "Workspace", testCase.Model)));
            base = testCase.state(sim(flight_input(cfg, testCase.File)));
            testCase.assertNotEqual(base, expected);
            testCase.useSetup(cfg);
            testCase.verifyEqual(testCase.state(sim(testCase.Model)), base, "bit for bit, sliders not moved");
            testCase.addTeardown(@() set_param(testCase.Model, "FastRestart", "off"));
            for fastRestart = ["off", "on"]
                set_param(testCase.Model, "FastRestart", fastRestart);
                testCase.verifyEqual(testCase.state(sim(testCase.Model)), base, "before, Fast Restart " + fastRestart);
                testCase.move("MC_ROLL_P", 9);
                testCase.move("force_forward_n", 4);
                testCase.verifyEqual(testCase.state(sim(testCase.Model)), expected, "moved, Fast Restart " + fastRestart);
                % The run tools take k from the cfg, whatever the sliders say, warn about nothing and leave the sliders bound.
                out = testCase.verifyWarningFree(@() sim_flight(flight_input(cfg, testCase.File)));
                testCase.verifyEqual(testCase.state(out), base, "run tool, Fast Restart " + fastRestart);
                testCase.verifyEqual(testCase.k().gains.MC_ROLL_P, 9, "the open model keeps the moved value");
                testCase.verifyEqual(testCase.k().external_wrench.force_frd_n, [4; 0; 0], "and the moved element");
                for value = [6 9; 1 4]   % MC_ROLL_P; force
                    testCase.move("MC_ROLL_P", value(1));
                    testCase.move("force_forward_n", value(2));
                    testCase.verifyEqual(testCase.k().gains.MC_ROLL_P, value(1), "still bound after a run tool");
                    testCase.verifyEqual(testCase.k().external_wrench.force_frd_n, [value(2); 0; 0], "still bound after a run tool");
                end
                testCase.verifyEqual(testCase.state(sim(testCase.Model)), expected, "moved again, Fast Restart " + fastRestart);
                testCase.move("MC_ROLL_P", px4_default_gains().px4_default_gains.MC_ROLL_P);
                testCase.move("force_forward_n", 0);
                testCase.verifyEqual(testCase.state(sim(testCase.Model)), base, "moved back, Fast Restart " + fastRestart);
            end
        end

        function lostBindingWarningComesBack(testCase)
            % Off only while a run tool runs, also when the run fails.
            id = "SimulinkHMI:errors:NonExistantBoundVariable";
            before = warning("query", id).state;
            testCase.addTeardown(@() warning(before, id));
            warning("on", id);
            testCase.useSetup(modelTunableTest.air());   % no waypoints: nothing to bind the two offset sliders to
            in = flight_input(modelTunableTest.air(), testCase.File);
            testCase.verifyWarningFree(@() sim_flight(in));
            testCase.verifyEqual(string(warning("query", id).state), "on");
            failed = testCase.verifyWarningFree(@() testCase.fails(in.setModelParameter("StopTime", "-1")));
            testCase.assertTrue(failed, "a stop time before the start is an error");
            testCase.verifyEqual(string(warning("query", id).state), "on", "after a failed run");
        end

        function runToolLeavesTheModelAsItWas(testCase)
            % After a run and after a failed one: k, its storage class and the changed mark are back, and the sliders act.
            cfg = modelTunableTest.air();
            testCase.useSetup(cfg);
            sim(testCase.Model);
            testCase.move("MC_ROLL_P", 9);
            testCase.addTeardown(@() set_param(testCase.Model, "FastRestart", "off"));
            for fastRestart = ["off", "on"]
                set_param(testCase.Model, "FastRestart", fastRestart);
                in = flight_input(cfg, testCase.File);
                before = testCase.k();
                testCase.assertEqual(before.gains.MC_ROLL_P, 9);
                testCase.assertNotEqual(before, in.Variables(string({in.Variables.Name}) == "k").Value.Value);
                for dirty = ["off", "on"]
                    for fails = [false, true]
                        run = in;
                        if fails, run = in.setModelParameter("StopTime", "-1"); end   % before the start
                        label = "Fast Restart " + fastRestart + ", dirty " + dirty + ", fails " + fails;
                        set_param(testCase.Model, "Dirty", dirty);
                        testCase.assertEqual(testCase.fails(run), fails, label);
                        after = getVariable(get_param(testCase.Model, "ModelWorkspace"), "k");
                        testCase.verifyEqual(after.Value, before, label);
                        testCase.verifyEqual(after.CoderInfo.StorageClass, models.tunable(0).CoderInfo.StorageClass, label);
                        testCase.verifyEqual(string(get_param(testCase.Model, "Dirty")), dirty, label);
                        for value = [7, 9]
                            testCase.move("MC_ROLL_P", value);
                            testCase.verifyEqual(testCase.k().gains.MC_ROLL_P, value, label);
                        end
                    end
                end
            end
        end

        function limitsDoNotClampAConfig(testCase)
            % Values beyond the slider ranges reach the model (classes 1a and 1b against run_loop).
            cfg = modelTunableTest.air();
            cfg.gains.MC_ROLL_P = 13;
            cfg.external_wrench = struct("force_frd_n", [8; 0; 0], "torque_frd_nm", zeros(3, 1));
            log = testCase.verifyWarningFree(@() run_flight(cfg, testCase.File));
            expected = run_loop(cfg);
            testCase.verifyEqual(log.state(:, 1:3), expected.state(:, 1:3), "AbsTol", 1e-6);
            testCase.verifyEqual(log.motor_cmd_rad_s, expected.motor_cmd_rad_s, "AbsTol", 3e-7);
        end

        function sliderActsDuringARun(testCase)
            cfg = modelTunableTest.air();
            testCase.useSetup(cfg);
            base = sim(testCase.Model).logsout.get("x_k").Values;
            run = simulation(testCase.Model);
            testCase.addTeardown(@() testCase.finish(run));
            step(run, PauseTime = 0.3);
            testCase.move("MC_ROLL_P", 9);
            testCase.verifyEqual(testCase.k().gains.MC_ROLL_P, 9);
            resume(run);
            limit = tic;
            while ~testCase.ended(run) && toc(limit) < 120, pause(0.1); end
            testCase.assertTrue(testCase.ended(run), "the run ends within 120 s");
            testCase.assertEmpty(run.SimulationOutput.ErrorMessage);
            moved = run.SimulationOutput.logsout.get("x_k").Values;
            testCase.assertEqual(moved.Time, base.Time);
            first = find(any(moved.Data ~= base.Data, 2), 1);
            testCase.assertNotEmpty(first, "the move changes the response");
            testCase.verifyGreaterThan(moved.Time(first), 0.3 - 1e-9, "nothing changes before the move");
            testCase.verifyLessThan(moved.Time(first), 0.35, "the response changes soon after it");
        end
    end
end
