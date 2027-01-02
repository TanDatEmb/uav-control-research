classdef setupWindowTest < matlab.unittest.TestCase
    % The window Flight setup (issue #405): tools/setup_window.m with its page, and the functions setup_*.m behind it. What the window
    % shows is what the model flies. Actions go in as the messages of the page (appdata "act"), the answer is the state for the page
    % (appdata "view"); the page itself reports what it drew (appdata "drawn").

    properties (Constant)
        Model = "uav_first_flight"
        Root = string(fileparts(fileparts(mfilename("fullpath"))))
    end

    properties
        D
        Fig
        Seen
    end

    methods (TestClassSetup)
        function setUp(testCase)
            for folder = ["src", "tools", "config", "config/ctrl", "config/scenario", "config/vehicle", "config/power", "config/env", "config/profiles"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(testCase.Root, folder)));
            end
            testCase.applyFixture(matlab.unittest.fixtures.EnvironmentVariableFixture("UCR_MISSION_DIR", ...
                testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder));
            testCase.applyFixture(matlab.unittest.fixtures.EnvironmentVariableFixture("UCR_TUNING_DIR", ...
                testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder));
        end
    end

    methods (TestMethodSetup)
        function freshModelAndWindow(testCase)
            testCase.addTeardown(@() modelEquivalenceTest.close());
            modelEquivalenceTest.close();
            load_system(fullfile(testCase.Root, "models", testCase.Model + ".slx"));
            testCase.D = setup_description();
            testCase.addTeardown(@() delete(findall(groot, "Type", "figure", "Tag", "setup")));
            testCase.Fig = setup_window(testCase.Model, @testCase.fakeStep);
        end
    end

    methods
        function view = act(testCase, varargin)
            send = getappdata(testCase.Fig, "act");
            send(struct(varargin{:}));
            view = testCase.view();
        end

        function view = view(testCase)
            view = getappdata(testCase.Fig, "view");
        end

        function S = model(testCase)
            S = rmfield(setup_state(testCase.Model, testCase.D), "wanted");
        end

        function labels = changes(testCase)
            labels = string(cellfun(@(c) c.label, testCase.view().changes, "UniformOutput", false));
        end

        function plan = plan(testCase)
            plan = testCase.view().plan;
            plan.steps = [plan.steps{:}];
        end

        function view = sendPlan(testCase, plan)
            view = testCase.act("do", "plan", "id", 1, "value", jsonencode(plan));
        end

        function noFlightInTheWorkspace(testCase)
            % Analyze looks at both places a flight is left (tools/latest_flight.m); what was there comes back after the test.
            for name = ["out", "last_flight"]
                if evalin("base", "exist('" + name + "', 'var')")
                    testCase.addTeardown(@assignin, "base", name, evalin("base", name));
                else
                    testCase.addTeardown(@evalin, "base", "clear " + name);
                end
                evalin("base", "clear " + name);
            end
        end

        function r = fakeStep(testCase, m, d, step, size, gains)
            % In place of a flight; a press during it must not count.
            testCase.Seen = struct("m", m, "d", d, "step", step, "size", size, "gains", gains, "flying", testCase.view().flying);
            testCase.act("do", "gains", "values", struct("MC_ROLL_P", 9));
            t = (-0.5:0.001:4)';
            r = struct("time_s", t, "command", size * (t >= 0), "response", size * (t >= 0.1), "unit", step.unit, "rise_s", 0.1, ...
                "overshoot_pct", 0, "settle_s", NaN, "touched_s", NaN, "log", struct());
        end

        function drawn = waitForPage(testCase, pill)
            clock = tic;
            drawn = struct("pill", "");
            while toc(clock) < 60
                drawn = getappdata(testCase.Fig, "drawn");
                if ~isempty(drawn) && string(drawn.pill) == pill, break, end
                pause(0.05);
            end
            testCase.assertNotEmpty(drawn, "the page did not answer");
        end
    end

    methods (Test)
        function anEditedMissionIsInTheModelAndInTheList(testCase)
            testCase.act("do", "flight", "value", "mission_wind");
            before = testCase.model();
            testCase.verifyEmpty(before.mission.own);
            plan = testCase.plan();
            plan.steps(5).duration_s = 12;
            plan.wind.gust_start_s = 50;
            view = testCase.sendPlan(plan);
            testCase.verifyFalse(view.note.error, view.note.text);
            testCase.verifyEqual(view.answered, 1);
            testCase.verifyEqual(testCase.changes(), ["Flight", "Step 5 duration", "Gust start", "Propeller", "Body drag", "Wind"]);
            table = getVariable(get_param(testCase.Model, "ModelWorkspace"), "k").Value.flight_sequence;
            file = mission_wind();
            testCase.verifyEqual(double(table.start_s(5:6)), [file.segments(5).start_s, file.segments(6).start_s + 4], "AbsTol", 1e-9);
            testCase.verifyEqual(model_p(testCase.Model).environment.gust_start_s, 50);
            testCase.verifyEqual(view.duration, file.duration_s + 4, "AbsTol", 1e-9);

            testCase.act("do", "putback", "field", "mission", "key", "wind.gust_start_s");
            testCase.verifyEqual(testCase.plan().wind.gust_start_s, 38);
            testCase.act("do", "putback", "field", "mission", "key", "step.5.duration_s");
            testCase.verifyTrue(isequaln(testCase.model(), before), "every value back is the file again");
            testCase.act("do", "undo"); testCase.act("do", "undo");
            testCase.verifyEqual(testCase.plan().steps(5).duration_s, 12);
            testCase.act("do", "vehicle", "key", "mass_kg", "value", 2.2);
            testCase.verifyEqual(testCase.plan().steps(5).duration_s, 12, "another change keeps the mission");
            testCase.act("do", "putback");
            testCase.verifyTrue(isequaln(testCase.model(), rmfield(testCase.D.defaults, "wanted")));
        end

        function aWrongOrderIsRefusedAndTheMissionStays(testCase)
            testCase.act("do", "flight", "value", "mission_wind");
            before = testCase.model();
            plan = testCase.plan();
            plan.steps = [plan.steps, plan.steps(1)];   % takeoff after land
            view = testCase.sendPlan(plan);
            testCase.verifyTrue(view.note.error);
            testCase.verifySubstring(view.note.text, "Takeoff");
            testCase.verifyTrue(isequaln(testCase.model(), before));
        end

        function aSavedMissionOpensAgain(testCase)
            testCase.act("do", "newmission");
            plan = testCase.plan();
            testCase.verifyEqual([plan.steps.kind], ["takeoff" "land"]);
            go = plan.steps(1); go.kind = "goto"; go.from = 0; go.north_m = 3; go.smooth = true;
            plan.steps = [plan.steps(1), go, go, go, go, plan.steps(2)];   % more than the file it started from
            plan.wind.on = true;
            view = testCase.sendPlan(plan);
            testCase.verifyFalse(view.note.error, view.note.text);
            testCase.verifyEqual(view.flight, "New mission");
            testCase.act("do", "save", "what", "mission", "name", "three steps");
            made = testCase.model();
            testCase.verifyEqual(testCase.view().flight, "three steps");
            testCase.act("do", "flight", "value", "first_flight");
            testCase.verifyEmpty(testCase.view().plan);
            view = testCase.act("do", "flight", "value", "three steps");
            testCase.verifyFalse(view.note.error, view.note.text);
            testCase.verifyEqual(string(view.missions), "three steps");
            testCase.verifyTrue(isequaln(testCase.model(), made));
            testCase.verifyEqual(view.flight, "three steps");
            plan = testCase.plan(); plan.steps(2).north_m = 4;
            testCase.verifyEqual(testCase.sendPlan(plan).flight, "three steps, changed");
            view = testCase.act("do", "save", "what", "mission", "name", "mission_wind");
            testCase.verifyTrue(view.note.error, "the name of a file");
        end

        function aStepThatThePageCannotMakeIsKeptThroughAFileAndPutBack(testCase)
            testCase.act("do", "flight", "value", "mission_step_responses");
            plan = testCase.plan();
            i = find([plan.steps.kind] == "kept", 1);
            goto_ = find([plan.steps.kind] == "goto", 1);
            swapped = plan;
            swapped.steps([i goto_]) = plan.steps([goto_ i]);
            view = testCase.sendPlan(swapped);
            testCase.verifyFalse(view.note.error, view.note.text);
            made = testCase.model().mission.own;
            testCase.act("do", "save", "what", "mission", "name", "swapped");
            testCase.act("do", "flight", "value", "first_flight");
            view = testCase.act("do", "flight", "value", "swapped");
            testCase.verifyFalse(view.note.error, view.note.text);
            testCase.verifyTrue(isequaln(testCase.model().mission.own.segments, made.segments));
            testCase.act("do", "putback", "field", "mission", "key", "step." + i + ".kind");
            view = testCase.act("do", "putback", "field", "mission", "key", "step." + goto_ + ".kind");
            testCase.verifyFalse(view.note.error, view.note.text);
            testCase.verifyEmpty(testCase.model().mission.own);
        end

        function aGustGoesAndComesBackWhole(testCase)
            testCase.act("do", "flight", "value", "mission_wind");
            plan = testCase.plan();
            plan.wind.gust = false;
            testCase.sendPlan(plan);
            testCase.verifyEqual(testCase.changes(), ["Flight", "Gust", "Propeller", "Body drag", "Wind"]);
            testCase.act("do", "putback", "field", "mission", "key", "wind.gust");
            testCase.verifyEmpty(testCase.model().mission.own);
            plan.wind.turbulence = "none";
            testCase.sendPlan(plan);
            testCase.act("do", "putback", "field", "mission", "key", "wind.gust");
            testCase.verifyEmpty(testCase.model().mission.own, "a gust brings back the turbulence it needs");
            plan.wind.turbulence = "light"; plan.wind.gust = true; plan.wind.gust_hold_m = -1;
            testCase.sendPlan(plan);
            rows = testCase.view().changes;
            testCase.verifyEqual(rows{2}.now, "to the end");
        end

        function theModelRefusesAMissionInAWrongOrder(testCase)
            bad = mission_turns();
            bad.segments(end + 1) = bad.segments(1);
            bad.segments(end).start_s = bad.duration_s;
            bad.duration_s = bad.duration_s + 10;
            before = testCase.model();
            testCase.verifyError(@() settings_choose(testCase.Model, "mission_turns", testCase.D.defaults.levels, bad), "mission:order");
            testCase.verifyTrue(isequaln(testCase.model(), before));
        end

        function theEditedMissionIsFlown(testCase)
            testCase.act("do", "newmission");
            plan = testCase.plan();
            plan.steps(1).duration_s = 12;
            go = plan.steps(1); go.kind = "goto"; go.from = 0; go.north_m = 3; go.duration_s = 8; go.smooth = true;
            plan.steps = [plan.steps(1), go];
            testCase.sendPlan(plan);
            S = setup_state(testCase.Model, testCase.D);
            log = tuning_fly(testCase.Model, testCase.D.controller, setup_mission(S.mission), S.gains);
            testCase.verifyEqual(log.time_s(end), 20, "AbsTol", 0.01);
            testCase.verifyEqual(log.state(end, 1:3), [3 0 -3], "AbsTol", 0.15);
            testCase.verifyEqual(log.state(find(log.time_s >= 11.9, 1), 1), 0, "AbsTol", 0.05);
        end

        function analyzeShowsWhatWasFlown(testCase)
            % The flight of Run, with its mission, wind, vehicle and gains, also after a later change in the window (#358).
            testCase.noFlightInTheWorkspace();
            testCase.act("do", "flight", "value", "mission_wind");
            testCase.act("do", "vehicle", "key", "arm_length_m", "value", 1.2 * testCase.D.defaults.vehicle.arm_length_m);
            testCase.act("do", "gains", "values", struct("MPC_THR_HOVER", 0.55, "MC_ROLL_P", 5));
            flown = model_p(testCase.Model);
            testCase.assertTrue(any(flown.environment.wind_ned_m_s), "a flight with wind");
            assignin("base", "out", sim(testCase.Model, "StopTime", "3", "ReturnWorkspaceOutputs", "on"));
            testCase.act("do", "putback");
            testCase.assertEmpty(testCase.changes());
            flight = testCase.verifyWarningFree(@latest_flight);
            testCase.verifyEqual(flight.source, "run");
            testCase.verifyTrue(isequaln(rmfield(flight.p, "n_steps"), rmfield(flown, "n_steps")), "mission, wind and vehicle of the flight");
            testCase.verifyEqual([flight.hover_thrust, flight.k.gains.MPC_THR_HOVER, flight.k.gains.MC_ROLL_P], [0.55 0.55 5]);
            before = findall(groot, "Type", "figure");
            testCase.addTeardown(@() delete(setdiff(findall(groot, "Type", "figure", "Name", "Flight analysis"), before)));
            view = testCase.act("do", "analyze");
            testCase.verifyEqual(string(view.note.text), "");
            drawn = setdiff(findall(groot, "Type", "figure", "Name", "Flight analysis"), before);
            testCase.assertNumElements(drawn, 1);
            tabs = string(get(findall(drawn, "Type", "uitab"), "Title"));
            testCase.verifyTrue(all(ismember(["Vibration and spectra", "Spectrograms", "Wind"], tabs)), "the spectra and the wind are in it");
        end

        function aFreshModelHasTheDefaultsAndThePageSaysSo(testCase)
            testCase.verifyEqual(testCase.model(), rmfield(testCase.D.defaults, "wanted"));
            testCase.verifyEmpty(testCase.view().changes);
            testCase.verifyTrue(all(cellfun(@(r) r.fits, testCase.view().calculated)), "the default gains fit the default vehicle");
            testCase.verifyEqual(string({testCase.D.parts.part, "esc"}), intersect(string({testCase.D.parts.part, "esc"}), ...
                string(fieldnames(testCase.D.defaults.levels))', "stable"));
            testCase.verifyNumElements(testCase.D.parts, numel(fieldnames(testCase.D.defaults.levels)) - 1, "every part, motor and ESC as one");
            drawn = testCase.waitForPage("All defaults");
            testCase.verifyEqual(string(drawn.pill), "All defaults");
            testCase.verifyEqual(string(drawn.error), "");
            testCase.verifySubstring(string(drawn.run), "Run ");
            testCase.act("do", "gains", "values", struct("MC_ROLL_P", 5));
            drawn = testCase.waitForPage("1 change");
            testCase.verifyEqual(string(drawn.pill), "1 change");
            testCase.verifyEqual(string(drawn.error), "");
            testCase.verifyEqual(string(get_param(testCase.Model, "Dirty")), "off");
        end

        function aChangeActsAtOnceAndGoesBackAlone(testCase)
            testCase.act("do", "gains", "values", struct("MC_ROLL_P", 5));
            testCase.act("do", "vehicle", "key", "mass_kg", "value", 2.6);
            testCase.verifyEqual(testCase.model().vehicle.mass_kg, 2.6);
            testCase.verifyEqual(testCase.model().gains.MC_ROLL_P, 5, "a vehicle change keeps the gains");
            testCase.verifyEqual(model_p(testCase.Model).mass_properties.mass_kg, 2.6, "RelTol", 1e-12);
            testCase.verifyEqual(testCase.changes(), ["Mass", "MC_ROLL_P"]);
            change = testCase.view().changes{1};
            testCase.verifyEqual([change.group, change.was, change.now], ["Vehicle", "2.0643", "2.6 kg"]);
            testCase.act("do", "putback", "field", "vehicle", "key", "mass_kg");
            testCase.verifyEqual(testCase.changes(), "MC_ROLL_P");
            testCase.verifyEmpty(vehicle_state(testCase.Model), "the default vehicle is no configuration of its own");
            testCase.act("do", "undo");
            testCase.verifyEqual(testCase.changes(), ["Mass", "MC_ROLL_P"]);
            testCase.act("do", "redo");
            testCase.verifyEqual(testCase.changes(), "MC_ROLL_P");
            view = testCase.act("do", "putback");
            testCase.verifyEmpty(view.changes);
            testCase.verifyEqual(testCase.model(), rmfield(testCase.D.defaults, "wanted"));
            testCase.act("do", "undo"); testCase.act("do", "undo"); testCase.act("do", "undo"); view = testCase.act("do", "undo");
            testCase.verifyFalse(view.undo);
            testCase.verifyTrue(view.redo);
            testCase.verifyEmpty(view.changes);
        end

        function armLengthAndThrustConstantActAtOnceAndGoBack(testCase)
            v = testCase.D.defaults.vehicle; was = model_p(testCase.Model);
            testCase.act("do", "vehicle", "key", "arm_length_m", "value", 1.2 * v.arm_length_m);
            testCase.act("do", "vehicle", "key", "thrust_coeff_n_s2", "value", 1.1 * v.thrust_coeff_n_s2);
            now = model_p(testCase.Model);
            testCase.verifyEqual([now.rotor.position_frd_m], [1.2; 1.2; 1] .* [was.rotor.position_frd_m], "RelTol", 1e-12);
            testCase.verifyEqual(now.propulsion.motor_thrust_coeff_n_s2, 1.1 * was.propulsion.motor_thrust_coeff_n_s2, "RelTol", 1e-12);
            testCase.verifyEqual(testCase.changes(), ["Arm length", "Thrust constant"]);
            testCase.act("do", "putback");
            testCase.verifyEqual(model_p(testCase.Model), was);
            testCase.verifyEmpty(vehicle_state(testCase.Model));
        end

        function theHoverThrustStaysWhenThePartsAroundItChange(testCase)
            testCase.act("do", "gains", "values", struct("MPC_THR_HOVER", 0.7));
            testCase.act("do", "vehicle", "key", "mass_kg", "value", 2.4);
            testCase.act("do", "level", "key", "atmosphere", "value", 2);
            testCase.verifyEqual(testCase.model().gains.MPC_THR_HOVER, 0.7);
        end

        function aVehicleThatCannotFlyStaysOutOfTheModel(testCase)
            view = testCase.act("do", "vehicle", "key", "mass_kg", "value", 5);
            testCase.verifySubstring(view.problem, "does not lift the weight");
            testCase.verifyEqual(view.vehicle.mass_kg, 5);
            testCase.verifyEqual(testCase.model().vehicle, testCase.D.defaults.vehicle);
            view = testCase.act("do", "run");
            testCase.verifyTrue(view.note.error);
            testCase.verifyEqual(string(get_param(testCase.Model, "SimulationStatus")), "stopped");
            testCase.act("do", "gains", "values", struct("MC_ROLL_P", 5));   % the rest still acts
            testCase.verifyEqual(testCase.model().gains.MC_ROLL_P, 5);
            testCase.verifyEqual(testCase.view().vehicle.mass_kg, 5);
            view = testCase.act("do", "vehicle", "key", "mass_kg", "value", 3);
            testCase.verifyEqual(view.problem, "");
            testCase.verifyEqual(testCase.model().vehicle.mass_kg, 3);
        end

        function aRefusedValueChangesNothingAndSaysWhy(testCase)
            before = testCase.model();
            view = testCase.act("do", "vehicle", "key", "mass_kg", "value", 100);
            testCase.verifyTrue(view.note.error);
            testCase.verifySubstring(view.note.text, "Mass must be");
            view = testCase.act("do", "gains", "values", struct("MC_ROLL_P", 99));
            testCase.verifySubstring(view.note.text, "MC_ROLL_P must be a number from 0 to 12");
            testCase.verifyFalse(view.undo, "nothing to undo");
            testCase.verifyEqual(testCase.model(), before);
            both = setup_state(testCase.Model, testCase.D);
            both.vehicle.mass_kg = 2.5; both.wanted.atmosphere = env.AtmosphereModel.isaAltitude; both.gains.MC_ROLL_P = 99;
            testCase.verifyError(@() setup_apply(testCase.Model, testCase.D, both), "tuning:limit");
            testCase.verifyEqual(testCase.model(), before, "the vehicle and the level go back too");
            testCase.verifyEmpty(vehicle_state(testCase.Model));
            only = setup_state(testCase.Model, testCase.D);
            only.vehicle.mass_kg = 2.5; only.gains.MC_ROLL_P = 99;
            testCase.verifyError(@() setup_apply(testCase.Model, testCase.D, only), "tuning:limit");
            testCase.verifyEqual(model_p(testCase.Model).mass_properties.mass_kg, before.vehicle.mass_kg, "RelTol", 1e-12, "p itself, not only its name");
            odd = before.vehicle; odd.mass_kg = 2 + 1i;
            testCase.verifyError(@() setup_check_vehicle(testCase.D, odd), "setup:limit");
        end

        function aFlightBringsItsLevelsAndGivesThemBack(testCase)
            testCase.act("do", "level", "key", "battery", "value", 2);
            view = testCase.act("do", "flight", "value", "mission_wind");
            own = mission_wind().levels;
            testCase.verifyNotEmpty(fieldnames(own));
            testCase.verifyEqual(sort(string(view.forced)), sort(string(fieldnames(own))));
            for part = string(fieldnames(own))', testCase.verifyEqual(testCase.model().levels.(part), own.(part), part); end
            testCase.verifySubstring(view.wind, "gust");
            gains = testCase.act("do", "gains", "values", struct("MC_ROLL_P", 5));
            testCase.verifyFalse(gains.note.error);
            testCase.act("do", "flight", "value", "first_flight");
            wanted = testCase.D.defaults.levels; wanted.battery = power.BatteryModel.rint;
            testCase.verifyEqual(testCase.model().levels, wanted);
            testCase.verifyEqual(testCase.view().wind, "No wind");
        end

        function motorAndEscChangeTogether(testCase)
            testCase.act("do", "level", "key", "motor", "value", 2);
            testCase.verifyEqual(testCase.model().levels.esc, propulsion.EscModel.governor);
            testCase.act("do", "putback", "field", "levels", "key", "motor");
            testCase.verifyEqual(testCase.model().levels, testCase.D.defaults.levels);
            testCase.act("do", "levelset", "value", 3);
            testCase.verifyEqual(testCase.model().levels, variant_sets().x500_L2);
            testCase.act("do", "putback");
            testCase.verifyEqual(testCase.model().levels, testCase.D.defaults.levels);
        end

        function theControllerFollowsTheVehicleOnlyOnRequest(testCase)
            v = testCase.D.defaults.vehicle;
            testCase.act("do", "vehicle", "key", "mass_kg", "value", 2.6);
            view = testCase.act("do", "vehicle", "key", "inertia_xx_kg_m2", "value", 1.25 * v.inertia_xx_kg_m2);
            testCase.verifyEqual(testCase.model().gains, testCase.D.defaults.gains, "not touched");
            rows = [view.calculated{:}];
            testCase.verifyEqual([rows.param], ["MPC_THR_HOVER", "MC_ROLLRATE_K", "MC_PITCHRATE_K", "MC_YAWRATE_K"]);
            testCase.verifyEqual([rows.fits], [false false true true]);
            testCase.verifyEqual(rows(1).value, vehicle_derived(testCase.D.vehicle, view.vehicle).hover_thrust, "AbsTol", 1e-4);
            testCase.verifyEqual(rows(2).value, 1.25, "AbsTol", 1e-3, "more inertia, more gain");
            view = testCase.act("do", "gains", "values", struct("MPC_THR_HOVER", rows(1).value, "MC_ROLLRATE_K", rows(2).value));
            testCase.verifyTrue(all(cellfun(@(r) r.fits, view.calculated)));
            v.tilt_deg = [3 3 3 3];
            out = vehicle_derived(testCase.D.vehicle, v);
            yaw = testCase.D.controller.calculators(4);
            testCase.verifyEqual(yaw.compute(out), out.yaw_gain_factor, "RelTol", 1e-9, "the value of alloc.yawGainForTilt");
        end

        function aSetForAnotherMotorLagIsNamed(testCase)
            view = testCase.act("do", "gainset", "value", "Tuned, motor lag 35 ms");
            testCase.verifyEqual(view.sets.gainsNow, "Tuned, motor lag 35 ms");
            testCase.verifySubstring(view.lag, "0.035 s. This vehicle has 0.0125 s");
            view = testCase.act("do", "gains", "values", struct("MPC_THR_HOVER", 0.62, "MC_ROLLRATE_K", 1.1));
            testCase.verifyNotEqual(view.lag, "", "values from the vehicle do not hide it");
            view = testCase.act("do", "vehicleset", "value", "x500, motor lag 35 ms");
            testCase.verifyEqual(view.sets.vehicleNow, "x500, motor lag 35 ms");
            testCase.verifyEqual(view.lag, "");
            testCase.verifyEqual(string(vehicle_state(testCase.Model).name), "x500, motor lag 35 ms", "the name goes to the log");
        end

        function ownGainSetsAreSavedAndOffered(testCase)
            testCase.act("do", "gains", "values", struct("MC_ROLL_P", 5));
            view = testCase.act("do", "save", "what", "gains", "name", "Mine");
            testCase.verifyTrue(any(string(view.sets.gains) == "Mine"));
            testCase.verifyEqual(view.sets.gainsNow, "Mine");
            testCase.act("do", "gainset", "value", "PX4 defaults");
            testCase.verifyEmpty(testCase.changes());
            testCase.act("do", "gainset", "value", "Mine");
            testCase.verifyEqual(testCase.changes(), "MC_ROLL_P");
            view = testCase.act("do", "save", "what", "gains", "name", "PX4 defaults");
            testCase.verifyTrue(view.note.error);
        end

        function aTestStepFliesWhatTheWindowShows(testCase)
            testCase.act("do", "gains", "values", struct("MC_ROLL_P", 5, "MPC_THR_HOVER", 0.62));
            view = testCase.act("do", "fly", "step", 2, "size", 8);
            testCase.verifyTrue(testCase.Seen.flying);
            testCase.verifyEqual(string(testCase.Seen.step.label), "Pitch");
            testCase.verifyEqual([testCase.Seen.size, testCase.Seen.gains.MC_ROLL_P, testCase.Seen.gains.MPC_THR_HOVER], [8, 5, 0.62]);
            testCase.verifyEmpty(fieldnames(testCase.Seen.d.flight), "no motor lag of its own");
            testCase.verifyFalse(view.flying);
            testCase.verifyEqual(view.gains.MC_ROLL_P, 5, "a press during the flight does not count");
            testCase.verifyLessThanOrEqual(numel(view.step.time), 500);
            testCase.verifyEqual(numel(view.step.time), numel(view.step.response));
        end

        function aChangeMadeElsewhereComesIntoTheWindow(testCase)
            tuning_apply(testCase.Model, testCase.D.controller, struct("MC_PITCH_P", 6));
            tick = getappdata(testCase.Fig, "tick");
            tick();
            testCase.verifyEqual(testCase.view().gains.MC_PITCH_P, 6);
            testCase.verifyEqual(testCase.changes(), "MC_PITCH_P");
            testCase.act("do", "flight", "value", "mission_wind");
            tuning_apply(testCase.Model, testCase.D.controller, struct("MC_PITCH_P", 7));
            tick();
            testCase.act("do", "flight", "value", "first_flight");
            testCase.verifyEqual(testCase.model().levels, testCase.D.defaults.levels, "the levels of the mission do not stay");
        end

        function noFlightNoAnalysisAndAClosedModelIsSaid(testCase)
            testCase.noFlightInTheWorkspace();
            view = testCase.act("do", "analyze");
            testCase.verifySubstring(view.note.text, "Fly first");
            close_system(testCase.Model, 0);
            view = testCase.act("do", "gains", "values", struct("MC_ROLL_P", 5));
            testCase.verifySubstring(view.note.text, "is closed");
        end
    end
end
