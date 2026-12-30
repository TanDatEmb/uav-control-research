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
            testCase.verifyEmpty(findobj(fig, "Tag", "field_arm_length_m", "-isa", "matlab.ui.control.NumericEditField"), "arm length is shown only");
        end
    end
end
