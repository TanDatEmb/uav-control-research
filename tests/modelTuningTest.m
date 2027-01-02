classdef modelTuningTest < matlab.unittest.TestCase
    % The tuning panel on models/uav_first_flight.slx (issue #356): a gain changed during a run acts from the next sample of its loop,
    % a test step is measured as eval.stepMetrics does, a saved set flies bit for bit like before. The window: tests/tuningPanelTest.m.

    properties (Constant)
        Model = "uav_first_flight"
    end

    properties
        File
    end

    properties (TestParameter)
        % parameter, new value, first signal that its loop computes with it, period of the loop in s
        loop = struct("rate", {{"MC_PITCHRATE_P", 0.25, "torque_sp", 0.002}}, "attitude", {{"MC_PITCH_P", 7, "rates_sp", 0.004}}, ...
            "velocity", {{"MPC_XY_VEL_P_ACC", 3, "vehicle_attitude_setpoint", 0.02}}, "position", {{"MPC_XY_P", 1.5, "vel_sp", 0.02}})
    end

    methods (TestClassSetup)
        function setUp(testCase)
            root = string(fileparts(fileparts(mfilename("fullpath"))));
            testCase.File = fullfile(root, "models", testCase.Model + ".slx");
            for folder = ["src", "tools", "tests", "config/scenario", "config/vehicle", "config/alloc", "config/ctrl", "config/estimator", ...
                    "config/profiles", "config/env", "config/power"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
            cache = sharedFlight.cache();
            previous = Simulink.fileGenControl("getConfig");
            Simulink.fileGenControl("set", "CacheFolder", cache, "CodeGenFolder", cache);
            testCase.addTeardown(@() Simulink.fileGenControl("set", "CacheFolder", previous.CacheFolder, ...
                "CodeGenFolder", previous.CodeGenFolder));
            testCase.applyFixture(matlab.unittest.fixtures.EnvironmentVariableFixture("UCR_TUNING_DIR", ...
                testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder));
        end
    end

    methods (TestMethodSetup)
        function freshModel(testCase)
            testCase.addTeardown(@() modelEquivalenceTest.close());
            modelEquivalenceTest.close();
            load_system(testCase.File);
            testCase.addTeardown(@() delete(findall(groot, "Type", "figure", "Tag", "tuning")));
        end
    end

    methods
        function signals = flight(testCase, at, change)
            % The default flight, held at the time at, where change() acts.
            [p, ic] = models.firstFlightSetup();
            run = simulation(Simulink.SimulationInput(testCase.Model).setModelParameter("StopTime", "16"));   % the way north starts at 15 s
            stop = onCleanup(@() modelTuningTest.halt(testCase.Model));
            step(run, "PauseTime", at);
            change();
            resume(run);
            clock = tic;
            while string(get_param(testCase.Model, "SimulationStatus")) ~= "stopped" && toc(clock) < 300, pause(0.05); end
            clear stop
            p.n_steps = round(16 / p.dt0);
            signals = flight_log(run.SimulationOutput, p, ic).signals;
        end
    end

    methods (Static)
        function halt(m)
            if string(get_param(m, "SimulationStatus")) ~= "stopped", set_param(m, "SimulationCommand", "stop"); end
        end
    end

    methods (Test)
        function aChangeActsFromTheNextSample(testCase, loop)
            [name, value, signal, period] = loop{:};
            at = 15.5;   % on a tick of every loop: the vehicle accelerates north, so every pitch loop has an error
            before = testCase.flight(at, @() []);
            tuning_panel(testCase.Model);
            field = findall(groot, "Tag", "field_" + name);
            function change()
                field.Value = value;
                field.ValueChangedFcn(field, []);
            end
            after = testCase.flight(at, @change);
            differs = false(height(before.(signal)), 1);
            for column = string(before.(signal).Properties.VariableNames)   % one by one: a bus also has integers
                differs = differs | any(before.(signal).(column) ~= after.(signal).(column) ...
                    & ~(isnan(before.(signal).(column)) & isnan(after.(signal).(column))), 2);
            end
            first = seconds(before.(signal).Time(find(differs, 1)));
            testCase.assertNotEmpty(first, "the change had no effect");
            testCase.verifyGreaterThanOrEqual(first, at - 1e-9);
            testCase.verifyLessThanOrEqual(first, at + period + 1e-9);
        end

        function aStepIsMeasuredAndASavedSetFliesTheSame(testCase)
            d = px4_tuning();
            k = @() get_param(testCase.Model, "ModelWorkspace").getVariable("k").Value;
            present = k();
            gains = d.defaults;
            for name = string(fieldnames(d.sets(2).changes))', gains.(name) = d.sets(2).changes.(name); end
            gains.MC_ROLL_P = 20 / 3;   % needs all digits
            north = d.steps([d.steps.label] == "North");
            r = tuning_step(testCase.Model, d, north, 1, gains);
            m = eval.stepMetrics(r.time_s, r.response, 0);
            testCase.verifyEqual([r.rise_s, r.overshoot_pct, r.settle_s], [m.rise_s, m.overshoot_pct, m.settle_s], "AbsTol", 1e-9);
            testCase.verifyEqual(r.response(end), 1, "AbsTol", 0.05);
            testCase.verifyEqual(r.command, double(r.time_s >= -1e-9));

            tuning_sets(d, "save", "mine", gains);
            again = tuning_step(testCase.Model, d, north, 1, tuning_sets(d, "load", "mine"));
            testCase.verifyTrue(isequaln(again.log.state, r.log.state), "bit for bit");
            plain = tuning_step(testCase.Model, d, north, 1, d.defaults);
            testCase.verifyNotEqual(plain.log.state, r.log.state, "the set matters");

            testCase.verifyEqual(k(), present, "the open model keeps its values");
            testCase.verifyEqual(string(get_param(testCase.Model, "Dirty")), "off");
            testCase.verifyEmpty(get_param(testCase.Model, "StartFcn"));
        end

        function thePanelIsToldWhenTheBuildEnds(testCase)
            d = px4_tuning();
            fig = tuning_panel(testCase.Model);
            seen = strings(1, 0);
            function record(phase), seen(end + 1) = phase + " " + string(get_param(testCase.Model, "SimulationStatus")); end
            setappdata(fig, "progress", @record);
            set_param(testCase.Model, "StopFcn", "disp('mine')", "Dirty", "off");
            text = evalc("tuning_step(testCase.Model, d, d.steps(1), 10, d.defaults);");
            testCase.verifyEqual(seen, "flying initializing");
            testCase.verifyFalse(contains(text, "mine"));
            wrong = d.defaults;
            wrong.MPC_VELD_LP = 0;
            testCase.verifyError(@() tuning_step(testCase.Model, d, d.steps(1), 10, wrong), ?MException);
            testCase.verifyEmpty(get_param(testCase.Model, "StartFcn"));
            testCase.verifyEqual(string(get_param(testCase.Model, "StopFcn")), "disp('mine')");
            testCase.verifyEqual(string(get_param(testCase.Model, "Dirty")), "off");
            set_param(testCase.Model, "FastRestart", "on");
            testCase.addTeardown(@() set_param(testCase.Model, "FastRestart", "off"));
            testCase.verifyError(@() tuning_step(testCase.Model, d, d.steps(1), 10, d.defaults), "tuning:running");
        end

        function aMissionKeepsTheOtherLevelsOfTheModel(testCase)
            d = px4_tuning();
            settings_choose(testCase.Model, "first_flight", variant_sets().x500_L1);
            mission = flight_timeline({3, "position_m", [0; 0; -1]});
            mission.levels = struct("wind", env.WindModel.steady);
            stub = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder;
            writelines(["function log = run_flight(cfg, m)"; "log = {cfg, m};"; "end"], fullfile(stub, "run_flight.m"));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(stub));
            in = tuning_fly(testCase.Model, d, mission, d.defaults);
            expected = variant_sets().x500_L1;
            expected.wind = env.WindModel.steady;
            for part = string(fieldnames(expected))', testCase.verifyEqual(in{1}.levels.(part), expected.(part), part); end
            testCase.verifyEqual(in{1}.motor_params, "motor_params_lag_35ms");
            testCase.verifyEqual(string(in{2}), testCase.Model);
        end

        function everyKindOfStepMovesItsAxis(testCase)
            d = px4_tuning();
            for step = d.steps(:)'
                r = tuning_step(testCase.Model, d, step, step.size, d.defaults);
                testCase.verifyEqual(r.unit, step.unit);
                testCase.verifyEqual(r.response(end), step.size, "RelTol", 0.15, step.label);
                testCase.verifyLessThan(max(abs(r.response(r.time_s < 0))), 0.05 * step.size, step.label + ": steady before the step");
            end
            for bad = {0, -1, NaN, 1e3, [1 1], 1 + 1i, single(1)}
                testCase.verifyError(@() tuning_step(testCase.Model, d, step, bad{1}, d.defaults), "tuning:limit");
            end
        end

        function aStepFliesTheVehicleThatIsApplied(testCase)
            % Issue #405: the Fly step flies the vehicle of the Vehicle tab; without one it keeps the motor of d.flight.
            d = px4_tuning();
            mission = flight_timeline({3, "position_m", [0; 0; -1]});
            stub = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder;
            writelines(["function log = run_flight(cfg, m)"; "log = {cfg, m};"; "end"], fullfile(stub, "run_flight.m"));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(stub));
            without = tuning_fly(testCase.Model, d, mission, d.defaults);
            testCase.verifyFalse(isfield(without{1}, "vehicle"), "no vehicle applied: none in the flight");
            testCase.verifyEqual(without{1}.motor_params, "motor_params_lag_35ms");
            v = vehicle_description().defaults;
            v.mass_kg = 1.3 * v.mass_kg; v.lag_up_s = 0.02;
            vehicle_apply(testCase.Model, struct("name", "Heavy", "values", v, "follow", false, "apply_yaw", false));
            testCase.addTeardown(@() vehicle_apply(testCase.Model, []));
            applied = tuning_fly(testCase.Model, d, mission, d.defaults);
            testCase.verifyEqual(applied{1}.vehicle.mass_kg, v.mass_kg);
            testCase.verifyEqual(applied{1}.vehicle.time_constant_up_s, 0.02);
        end

        function aHeavyVehicleHoldsItsHeightInAnAttitudeStep(testCase)
            % Issue #405: with the hover thrust of the lighter default vehicle it fell 5 m in 2.2 s and the ground stopped the roll.
            d = px4_tuning();
            v = vehicle_description().defaults;
            v.mass_kg = 2.6;
            vehicle_apply(testCase.Model, struct("name", "Heavy", "values", v, "follow", false, "apply_yaw", false));
            testCase.addTeardown(@() vehicle_apply(testCase.Model, []));
            r = tuning_step(testCase.Model, d, d.steps(1), 10, d.defaults);
            in = r.time_s >= 0;
            testCase.verifyLessThan(abs(r.log.state(end, 3) + d.height_m), 1, "height after the step");
            testCase.verifyEqual(r.touched_s, NaN);
            testCase.verifyEqual(r.response(end), 10, "AbsTol", 0.5);
            testCase.verifyGreaterThan(min(r.response(in & r.time_s > 1)), 9);
        end

        function settingsKeepsTunedGains(testCase)
            d = px4_tuning();
            tuning_apply(testCase.Model, d, struct("MC_ROLL_P", 7));
            settings_choose(testCase.Model, "roll_step", variant_sets().x500_L1);
            k = get_param(testCase.Model, "ModelWorkspace").getVariable("k").Value;
            testCase.verifyEqual(k.gains.MC_ROLL_P, 7);
            testCase.verifyEqual(rmfield(k.gains, ["MC_ROLL_P", "MPC_THR_HOVER"]), rmfield(d.defaults, "MC_ROLL_P"));
        end
    end
end
