classdef vehicleConfigTest < matlab.unittest.TestCase
    % The vehicle configuration panel (issue #355): computed values, refusal of invalid values, saved sets, and the open model
    % taking a vehicle without a build (tools/vehicle_apply.m, tools/vehicle_panel.m).

    properties (Constant)
        Model = "uav_first_flight"
    end

    properties
        Root
        Description
    end

    methods (TestClassSetup)
        function setUp(testCase)
            testCase.Root = string(fileparts(fileparts(mfilename("fullpath"))));
            for folder = ["src", "tools", "tests", "config", "config/vehicle", "config/alloc", "config/ctrl", ...
                    "config/estimator", "config/profiles", "config/env", "config/power", "config/scenario"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(testCase.Root, folder)));
            end
            testCase.Description = vehicle_description();
            cache = sharedFlight.cache();
            previous = Simulink.fileGenControl("getConfig");
            Simulink.fileGenControl("set", "CacheFolder", cache, "CodeGenFolder", cache);
            testCase.addTeardown(@() Simulink.fileGenControl("set", "CacheFolder", previous.CacheFolder, ...
                "CodeGenFolder", previous.CodeGenFolder));
        end
    end

    methods (Static)
        function state = state(name, values, follow, yaw)
            state = struct("name", name, "values", values, "follow", follow, "apply_yaw", yaw);
        end

        function cfg = flight()
            cases = first_flight_cases();
            cfg = case_config(cases([cases.name] == "trim_hover"));
            cfg.duration_s = 2;
        end

        function leave()
            delete(findall(groot, "Type", "figure", "Tag", "vehicle"));
            if ~bdIsLoaded(vehicleConfigTest.Model), return, end
            closeModel = onCleanup(@() modelEquivalenceTest.close());
            set_param(vehicleConfigTest.Model, "FastRestart", "off");
            vehicle_apply(vehicleConfigTest.Model, []);
        end
    end

    methods (Test)
        function theComputedValuesFollowTheEnteredOnes(testCase)
            d = testCase.Description;
            base = vehicle_derived(d, d.defaults);
            testCase.verifyEmpty(base.problems);
            profile = x500_corrected().x500_corrected;
            testCase.verifyEqual(base.hover_thrust, profile.MPC_THR_HOVER, "AbsTol", 0.01, "hover thrust is the unit of MPC_THR_HOVER");
            testCase.verifyEqual(base.thrust_to_weight * base.hover_thrust, 1, "AbsTol", 1e-12);
            heavy = d.defaults; heavy.mass_kg = 1.2 * heavy.mass_kg;
            more = vehicle_derived(d, heavy);
            testCase.verifyEqual(more.thrust_to_weight, base.thrust_to_weight / 1.2, "RelTol", 1e-12);
            testCase.verifyEqual(more.hover_speed_rad_s, base.hover_speed_rad_s * sqrt(1.2), "RelTol", 1e-12);
            tilted = d.defaults; tilted.tilt_deg = [3 3 3 3];
            testCase.verifyLessThan(vehicle_derived(d, tilted).yaw_gain_factor, 1, "a tilt adds yaw torque, so the gain for the same loop is lower");
        end

        function invalidValuesAreRefused(testCase)
            d = testCase.Description;
            flat = d.defaults; flat.inertia_zz_kg_m2 = 3 * flat.inertia_xx_kg_m2;
            testCase.verifyNotEmpty(vehicle_derived(d, flat).problems, "inertia that breaks the triangle inequality");
            weak = d.defaults; weak.mass_kg = 2 * d.defaults.thrust_coeff_n_s2 * 1e6 * 4 / d.g;
            testCase.verifyNotEmpty(vehicle_derived(d, weak).problems, "thrust too low to hover");
            bad = d.defaults; bad.lag_up_s = 0;
            testCase.verifyNotEmpty(vehicle_derived(d, bad).problems, "a lag of zero");
            wrong = d.defaults; wrong.tilt_deg = [6 0 0 0];
            testCase.verifyNotEmpty(vehicle_derived(d, wrong).problems, "tilt above 5 deg");
            uneven = d.defaults; uneven.tilt_deg = [3 0 1 2];
            testCase.verifyEmpty(vehicle_derived(d, uneven).problems, "uneven tilt is no warning and no refusal");
        end

        function namedSetsRoundTrip(testCase)
            d = testCase.Description;
            name = "test set " + string(feature("getpid"));
            testCase.addTeardown(@() delete(fullfile(prefdir, "uav_vehicle_sets", name + ".mat")));
            v = d.defaults; v.mass_kg = 2.5; v.tilt_deg = [1 2 3 4];
            vehicle_sets(d, "save", name, v);
            testCase.verifyTrue(ismember(name, vehicle_sets(d, "list")));
            testCase.verifyEqual(vehicle_sets(d, "load", name), v);
            testCase.verifyError(@() vehicle_sets(d, "save", "bad/name", v), "vehicle_sets:name");
            testCase.verifyError(@() vehicle_sets(d, "load", "no such set", v), "vehicle_sets:file");
        end

        function aChangedVehicleActsWithoutABuildAndIsNamedInTheLog(testCase)
            d = testCase.Description;
            modelEquivalenceTest.close(); load_system(fullfile(testCase.Root, "models", testCase.Model + ".slx"));
            testCase.addTeardown(@() vehicleConfigTest.leave());
            cfg = vehicleConfigTest.flight();
            plain = run_flight(cfg);
            testCase.verifyEqual(plain.vehicle_name, "");
            configBefore = dir(fullfile(testCase.Root, "config", "**", "*.m"));
            built = @() string({dir(fullfile(sharedFlight.cache(), "slprj", "**", "*.l")).name});
            before = built();
            v = d.defaults; v.mass_kg = 1.2 * v.mass_kg; v.lag_up_s = 0.035; v.lag_down_s = 0.035;
            v.command_delay_s = 0.004; v.tilt_deg = [1 2 3 4]; v.battery_capacity_ah = 4; v.esc_current_max_a = 18;
            vehicle_apply(testCase.Model, vehicleConfigTest.state("heavy", v, false, false));
            p = model_p(testCase.Model);
            testCase.verifyEqual(p.mass_properties.mass_kg, v.mass_kg);
            testCase.verifyEqual(p.propulsion.time_constant_up_s, v.lag_up_s);
            testCase.verifyEqual(p.propulsion.command_delay_s, v.command_delay_s);
            testCase.verifyEqual(p.battery_params.cell_capacity_ah, v.battery_capacity_ah);
            testCase.verifyEqual(p.propulsion.motor.esc_current_max_a, v.esc_current_max_a);
            changed = run_flight(cfg);
            testCase.verifyEqual(changed.vehicle_name, "heavy");
            testCase.verifyGreaterThan(max(abs(changed.state(end, :) - plain.state(end, :))), 1e-3, "a model that kept the old values fails");
            testCase.verifyEqual(built(), before, "no block is built again");
            vehicle_apply(testCase.Model, vehicleConfigTest.state("heavy", v, false, false));
            again = run_flight(cfg);
            testCase.verifyEqual(again.state, changed.state, "the same configuration flies bit for bit the same");
            testCase.verifyEqual(dir(fullfile(testCase.Root, "config", "**", "*.m")), configBefore, "config/ is not changed");
            vehicle_apply(testCase.Model, []);
            testCase.verifyEqual(run_flight(cfg).state, plain.state, "back to config/");
        end

        function theLagMeasuredAtMotorLevelL1IsTheEnteredOne(testCase)
            % The governor gains follow the lag through rotor_params, so a step of the L1 motor has the time constant that was
            % entered; the tolerance is that of tests/propulsionMotorEscL1Test.m (smallStepHasTheGzTimeConstant).
            d = testCase.Description;
            for entered = [0.0125 0.02]
                cfg = vehicleConfigTest.flight();
                cfg.levels = variant_sets().x500_L1;
                cfg = vehicle_cfg(cfg, vehicleConfigTest.state("lag", setfield(setfield(d.defaults, "lag_up_s", entered), "lag_down_s", entered), false, false));
                [p, ~] = models.firstFlightSetup(cfg);
                motor = p.propulsion.motor;
                dt = p.dt0; kq = p.propulsion.rotor_moment_coeff_nm_s2; bus = p.battery_params.bus_voltage_v;
                omega = zeros(1, round(2 / dt)); w = 700; integrator = 0;
                for k = 1:numel(omega)
                    [duty, coasting, integrator] = propulsion.escGovernorStep(750, w, integrator, bus, p.propulsion.SIM_GZ_EC_MAX, kq, motor, dt);
                    w = propulsion.dcMotorSpeedStep(w, duty, coasting, bus, kq, motor, dt);
                    omega(k) = w;
                end
                level = 700 + (1 - exp(-1)) * 50;
                i = find(omega >= level, 1);
                before = [700 omega];
                measured = dt * (i - 1 + (level - before(i)) / (before(i + 1) - before(i)));
                testCase.verifyEqual(measured, entered, "RelTol", 0.1, "lag " + entered + " s at L1");
            end
        end

        function aLagThatMotorLevelL1CannotReachIsRefusedThere(testCase)
            d = testCase.Description;
            limit = vehicle_lag_limit(d.defaults);
            testCase.verifyGreaterThan(limit, d.defaults.lag_up_s);
            v = d.defaults; v.lag_up_s = 1.5 * limit; v.lag_down_s = v.lag_up_s;
            cfg = struct("levels", variant_sets().x500_L1);
            testCase.verifyError(@() vehicle_cfg(cfg, vehicleConfigTest.state("slow", v, false, false)), "vehicle_cfg:lagL1");
            cfg.levels = variant_sets().x500_L0;
            testCase.verifyWarningFree(@() vehicle_cfg(cfg, vehicleConfigTest.state("slow", v, false, false)));
        end

        function theControllerFollowsOnlyOnRequest(testCase)
            d = testCase.Description;
            modelEquivalenceTest.close(); load_system(fullfile(testCase.Root, "models", testCase.Model + ".slx"));
            testCase.addTeardown(@() vehicleConfigTest.leave());
            workspace = get_param(testCase.Model, "ModelWorkspace");
            nominal = getVariable(workspace, "k").Value.gains.MPC_THR_HOVER;
            v = d.defaults; v.mass_kg = 1.2 * v.mass_kg;
            vehicle_apply(testCase.Model, vehicleConfigTest.state("heavy", v, false, false));
            testCase.verifyEqual(getVariable(workspace, "k").Value.gains.MPC_THR_HOVER, nominal, "controller unchanged");
            vehicle_apply(testCase.Model, vehicleConfigTest.state("heavy", v, true, false));
            testCase.verifyEqual(getVariable(workspace, "k").Value.gains.MPC_THR_HOVER, vehicle_derived(d, v).hover_thrust, ...
                "AbsTol", 1e-12, "controller follows");
            t = d.defaults; t.tilt_deg = [3 3 3 3];
            default = px4_default_gains().px4_default_gains.MC_YAWRATE_K;
            vehicle_apply(testCase.Model, vehicleConfigTest.state("tilted", t, false, true));
            testCase.verifyEqual(getVariable(workspace, "k").Value.gains.MC_YAWRATE_K, default * vehicle_derived(d, t).yaw_gain_factor, ...
                "RelTol", 1e-12);
        end

        function armLengthAndThrustConstantReachThePlantAndTheMixer(testCase)
            d = testCase.Description;
            v = d.defaults; v.tilt_deg = [3 3 3 3];   % upright motors have the same normalised mixer for every arm
            [p0, ic0] = models.firstFlightSetup(vehicle_cfg(vehicleConfigTest.flight(), vehicleConfigTest.state("a", v, false, false)));
            v.arm_length_m = 1.3 * v.arm_length_m; v.thrust_coeff_n_s2 = 1.2 * v.thrust_coeff_n_s2;
            [p, ic] = models.firstFlightSetup(vehicle_cfg(vehicleConfigTest.flight(), vehicleConfigTest.state("b", v, false, false)));
            hubs = [1.3 * 0.174 * [1 -1 1 -1; 1 -1 -1 1]; -0.06 * ones(1, 4)];
            testCase.verifyEqual([p.rotor.position_frd_m], hubs, "RelTol", 1e-12);
            testCase.verifyEqual(p.vehicle.motor_pos_frd_m, hubs, "RelTol", 1e-12);
            for n = 0:3
                testCase.verifyEqual([p.alloc.("CA_ROTOR" + n + "_PX"); p.alloc.("CA_ROTOR" + n + "_PY")], hubs(1:2, n + 1), "RelTol", 1e-12);
            end
            testCase.verifyEqual(p.M, alloc.mixMatrix(alloc.effectivenessMatrix(p.alloc)));
            testCase.verifyGreaterThan(max(abs(p.M - p0.M), [], "all"), 1e-3, "a mixer of the old arm fails");
            kF = 1.2 * 8.54858e-06;
            testCase.verifyEqual([p.vehicle.motor_thrust_coeff_n_s2, p.propulsion.motor_thrust_coeff_n_s2, p.propulsion.blade.motor_thrust_coeff_n_s2], ...
                [kF kF kF], "RelTol", 1e-12);
            testCase.verifyEqual(p.propulsion.rotor_moment_coeff_nm_s2, 0.016 * kF, "RelTol", 1e-12);
            testCase.verifyEqual(ic.force(3), 1.2 * ic0.force(3), "RelTol", 1e-9, "the same command gives 1.2 times the thrust");
            gain = @(p) p.propulsion.motor_thrust_coeff_n_s2 * diag(alloc.effectivenessMatrix(p.alloc) * p.M);
            ratio = gain(p) ./ gain(p0);   % real torque and thrust per command, tilted motors
            tilted = vehicle_derived(d, setfield(d.defaults, "tilt_deg", [3 3 3 3])).loop_gain_factor;
            testCase.verifyEqual(vehicle_derived(d, v).loop_gain_factor ./ tilted, ratio([1 2 3 6])', "RelTol", 1e-3);
            testCase.verifyEqual(p.mass_properties, p0.mass_properties, "mass and inertia are values of their own");
        end

        function theDefaultVehicleIsBitIdenticalToNone(testCase)
            d = testCase.Description;
            cfg = vehicleConfigTest.flight();
            [p0, ic0] = models.firstFlightSetup(cfg);
            [p, ic] = models.firstFlightSetup(vehicle_cfg(cfg, vehicleConfigTest.state("x500", d.defaults, false, false)));
            testCase.verifyTrue(isequaln(p, p0));
            testCase.verifyTrue(isequaln(ic, ic0));
        end

        function theLimitsOfTheThrustConstantFlyAtEveryPropellerLevel(testCase)
            d = testCase.Description;
            row = d.table(d.table.name == "thrust_coeff_n_s2", :);
            for kF = [row.min row.max]
                v = d.defaults; v.thrust_coeff_n_s2 = kF; v.mass_kg = min(v.mass_kg, 0.5 * v.mass_kg * kF / d.defaults.thrust_coeff_n_s2 + 0.25);
                testCase.verifyEmpty(vehicle_derived(d, v).problems);
                for level = enumeration("propulsion.PropellerModel")'
                    cfg = vehicleConfigTest.flight(); cfg.levels = struct("propeller", level);
                    [p, ic] = models.firstFlightSetup(vehicle_cfg(cfg, vehicleConfigTest.state("k", v, false, false)));
                    t = p.propulsion.advance_ratio_table;
                    testCase.verifyEqual(numel(t.advance_ratio), 20, "a fixed size, so no build");
                    testCase.verifyGreaterThan([diff(t.advance_ratio); t.thrust_coeff; t.power_coeff], 0);
                    testCase.verifyEqual(t.thrust_coeff(end) / t.thrust_coeff(5), 0.045, "AbsTol", 0.005, "the table ends at the same share of the hover thrust");
                    testCase.verifyLessThan(ic.force(3), 0, string(level));
                end
            end
            v.thrust_coeff_n_s2 = 4 * d.defaults.thrust_coeff_n_s2;
            testCase.verifySubstring(join(vehicle_derived(d, v).problems), "too high for this propeller");
        end

        function theNotesSayWhatTheControllerDoesNotFollow(testCase)
            d = testCase.Description;
            base = vehicle_derived(d, d.defaults);
            testCase.verifyEmpty(base.notes);
            testCase.verifyEqual(base.loop_gain_factor, ones(1, 4), "RelTol", 1e-12);
            v = d.defaults; v.arm_length_m = 1.5 * v.arm_length_m; v.thrust_coeff_n_s2 = 1.2 * v.thrust_coeff_n_s2; v.inertia_xx_kg_m2 = 1.25 * v.inertia_xx_kg_m2;
            out = vehicle_derived(d, v);
            testCase.verifyEqual(out.loop_gain_factor, [1.5 * 1.2 / 1.25, 1.5 * 1.2, 1.2, 1.2], "RelTol", 1e-9);
            testCase.verifyNumElements(out.notes, 2, "loop gains and hover thrust");
            v = d.defaults; v.arm_length_m = 0;
            testCase.verifyNotEmpty(vehicle_derived(d, v).problems);
            low = d.defaults; low.thrust_coeff_n_s2 = 2 * low.thrust_coeff_n_s2;
            testCase.verifyLessThan(vehicle_lag_limit(low), vehicle_lag_limit(d.defaults), "more drag torque, a faster motor");
        end

        function theModelFliesTheNewArmLengthAndThrustConstantWithoutABuild(testCase)
            d = testCase.Description;
            modelEquivalenceTest.close(); load_system(fullfile(testCase.Root, "models", testCase.Model + ".slx"));
            testCase.addTeardown(@() vehicleConfigTest.leave());
            cases = first_flight_cases();
            c = cases([cases.name] == "roll_step");
            cfg = case_config(c);
            plain = run_flight(cfg);
            built = @() string({dir(fullfile(sharedFlight.cache(), "slprj", "**", "*.l")).name});
            before = built();
            testCase.assertNotEmpty(before);
            v = d.defaults; v.arm_length_m = 1.2 * v.arm_length_m; v.thrust_coeff_n_s2 = 1.1 * v.thrust_coeff_n_s2;
            vehicle_apply(testCase.Model, vehicleConfigTest.state("long arm", v, false, false));
            p = model_p(testCase.Model);
            testCase.verifyEqual(hypot(p.rotor(1).position_frd_m(1), p.rotor(1).position_frd_m(2)), v.arm_length_m, "RelTol", 1e-12);
            testCase.verifyEqual(p.alloc.CA_ROTOR0_PX, p.rotor(1).position_frd_m(1));
            changed = run_flight(cfg);
            testCase.verifyEqual(built(), before, "no block is built again");
            at = @(log, t) interp1(log.time_s, log.state, t);
            early = at(changed, 0.005) - at(plain, 0.005);
            testCase.verifyEqual(early(6), -0.1 * d.g * 0.005, "RelTol", 0.1, "10 % more thrust than the weight at the start");
            step = c.events(1).start_s;
            rate = @(log) [0 0 0 0 0 0 0 0 0 0 1 0 0] * (at(log, step + 0.006) - at(log, step))';
            testCase.verifyEqual(rate(changed) / rate(plain), 1.2 * 1.1, "RelTol", 0.05, "roll torque before the feedback acts: arm times thrust");
        end

        function aBadValueOrARunChangesNothing(testCase)
            d = testCase.Description;
            modelEquivalenceTest.close(); load_system(fullfile(testCase.Root, "models", testCase.Model + ".slx"));
            testCase.addTeardown(@() vehicleConfigTest.leave());
            before = model_p(testCase.Model);
            bad = d.defaults; bad.inertia_zz_kg_m2 = 3 * bad.inertia_xx_kg_m2;
            testCase.verifyError(@() vehicle_apply(testCase.Model, vehicleConfigTest.state("bad", bad, false, false)), "vehicle_apply:invalid");
            testCase.verifyEqual(model_p(testCase.Model), before, "the model stays as it was");
            testCase.verifyEmpty(vehicle_state(testCase.Model));
            set_param(testCase.Model, "FastRestart", "on");
            testCase.addTeardown(@() set_param(testCase.Model, "FastRestart", "off"));
            testCase.verifyError(@() vehicle_apply(testCase.Model, vehicleConfigTest.state("x", d.defaults, false, false)), "vehicle_apply:running");
        end

        function thePanelOpensWithTheVehicleThatIsApplied(testCase)
            % Issue 398: apply, close, open again: the numbers stay, the state line says what the next Run flies.
            d = testCase.Description;
            modelEquivalenceTest.close(); load_system(fullfile(testCase.Root, "models", testCase.Model + ".slx"));
            testCase.addTeardown(@() vehicleConfigTest.leave());
            testCase.addTeardown(@() delete(findall(groot, "Type", "figure", "Tag", "vehicle")));
            text = @(fig) string(findobj(fig, "Tag", "state").Text);
            fig = vehicle_panel(testCase.Model, d);
            testCase.verifySubstring(text(fig), "config/");
            testCase.verifySubstring(text(fig), "nothing to apply");
            v = d.defaults; v.mass_kg = 1.2 * v.mass_kg;
            field = findobj(fig, "Tag", "field_mass_kg");
            field.Value = v.mass_kg; field.ValueChangedFcn(field, []);
            testCase.verifySubstring(text(fig), "not applied yet");
            testCase.verifySubstring(text(fig), "not a saved configuration");
            apply = findobj(fig, "Tag", "apply"); apply.ButtonPushedFcn(apply, []);
            testCase.verifySubstring(text(fig), "Next Run: ""Own values""");
            testCase.verifySubstring(text(fig), "nothing to apply");
            fig = vehicle_panel(testCase.Model, d);   % open again
            testCase.verifyEqual(findobj(fig, "Tag", "field_mass_kg").Value, v.mass_kg, "the applied mass is shown, not the default");
            testCase.verifySubstring(text(fig), "Next Run: ""Own values""");
            testCase.verifySubstring(text(fig), "nothing to apply");
            cfg = vehicleConfigTest.flight();
            testCase.verifyEqual(run_flight(cfg).vehicle_name, "Own values", "the next flight takes the applied vehicle");
            testCase.verifyEqual(vehicle_state(testCase.Model).values.mass_kg, v.mass_kg);
        end

        function thePanelShowsComputedValuesAndRefusesInvalidOnes(testCase)
            testCase.addTeardown(@() delete(findall(groot, "Type", "figure", "Tag", "vehicle")));
            fig = vehicle_panel("no_model", testCase.Description);
            d = testCase.Description;
            testCase.verifyEqual(string(findobj(fig, "Tag", "derived_1").Text), string(sprintf("%.3g", vehicle_derived(d, d.defaults).thrust_to_weight)));
            field = findobj(fig, "Tag", "field_inertia_zz_kg_m2");
            field.Value = 3 * d.defaults.inertia_xx_kg_m2; field.ValueChangedFcn(field, []);
            testCase.verifyEqual(string(findobj(fig, "Tag", "apply").Enable), "off");
            testCase.verifyNotEmpty(findobj(fig, "Tag", "problems").Text);
            testCase.verifyEqual(string(findobj(fig, "Tag", "set").Value), "Own values");
            defaults = findobj(fig, "Tag", "defaults"); defaults.ButtonPushedFcn(defaults, []);
            testCase.verifyEmpty(char(findobj(fig, "Tag", "problems").Text), "nothing to say about the default vehicle");
            for name = ["arm_length_m", "thrust_coeff_n_s2"]
                field = findobj(fig, "Tag", "field_" + name, "-isa", "matlab.ui.control.NumericEditField");
                testCase.assertNumElements(field, 1, name + " can be changed");
                field.Value = 1.2 * d.defaults.(name); field.ValueChangedFcn(field, []);
            end
            testCase.verifyEqual(string(findobj(fig, "Tag", "apply").Enable), "on");
            testCase.verifySubstring(string(findobj(fig, "Tag", "problems").Text), "x 1.44 (roll)", "the user reads that the loop is faster");
        end
    end
end
