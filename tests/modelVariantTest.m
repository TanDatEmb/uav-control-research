classdef modelVariantTest < matlab.unittest.TestCase
    % The Variant Subsystems of models/uav_first_flight.slx (issue #152, ADR-0006 D77): structure, one source for the level,
    % each level against tools/run_loop.m, and a switch under Fast Restart. The L0 flight itself is
    % tests/modelEquivalenceTest.m. Tolerance classes of ADR-0006 D60 as in tests/modelAirStartTest.m (1a, 1b, 1d).
    % Needs the project open (bus types and selectors from model_data.sldd).

    properties (Constant)
        Model = "uav_first_flight"
    end

    properties
        File
        Root
    end

    properties (TestParameter)
        physical = {'bemt', 'advanceRatioTable'}
    end

    methods (TestClassSetup)
        function setUp(testCase)
            testCase.Root = string(fileparts(fileparts(mfilename("fullpath"))));
            testCase.File = fullfile(testCase.Root, "models", testCase.Model + ".slx");
            for folder = ["src", "tools", "tests", "config", "config/vehicle", "config/alloc", "config/ctrl", ...
                    "config/estimator", "config/profiles", "config/env", "config/power"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(testCase.Root, folder)));
            end
            cache = sharedFlight.cache();
            previous = Simulink.fileGenControl("getConfig");
            Simulink.fileGenControl("set", "CacheFolder", cache, "CodeGenFolder", cache);
            testCase.addTeardown(@() Simulink.fileGenControl("set", "CacheFolder", previous.CacheFolder, ...
                "CodeGenFolder", previous.CodeGenFolder));
            testCase.addTeardown(@() modelEquivalenceTest.close());
            modelEquivalenceTest.close();
        end
    end

    methods (Static)
        function cfg = moving()
            % In the air at 3 m/s north and 1 m/s east with roll and yaw rates, 1 s: propeller drag and rolling moment act.
            cfg = struct("duration_s", 1, "seed", 1, "profile", "x500_corrected", ...
                "initial_state", [0; 0; -10; 3; 1; 0; 1; 0; 0; 0; 0.1; 0; 0.2], "attitude_control", true, ...
                "thrust_sp", [0; 0; -loopAttitudeStepTest.hoverThrust("x500_corrected")], "position_control", true, ...
                "position_sp_times_s", 0, "position_sp", [1; 0; -10]);
        end

        function set = physicalSet(level)
            % The set x500_L2 with another propeller level.
            set = variant_sets().x500_L2;
            set.propeller = propulsion.PropellerModel.(level);
        end

        function more = switchedOn(names)
            % Rows for useCopyAt that turn on feature switches of p_propulsion (ADR-0005 D38).
            more = ["vehicle/rotor_params.m" + strings(numel(names), 1), """" + names(:) + """, false", """" + names(:) + """, true"];
        end

        function slots = slots()
            % One struct per swappable row of the schedule: part, level (field of p), owner (its first name), block, rate field.
            rows = models.firstFlightSchedule();
            rows = rows([rows.level] ~= "");
            slots = struct("part", {}, "level", {}, "owner", {}, "block", {}, "rate", {});
            for row = rows
                names = split(row.level, ".");
                slots(end + 1) = struct("part", names(end), "level", row.level, "owner", names(1), ...
                    "block", models.pagePath(row.scope + "/" + row.block), "rate", "dt" + regexp(row.scope, "(?<=/g)\d", "match", "once")); %#ok<AGROW>
            end
        end

        function value = level(p, slot)
            at = cellstr(split(slot.level, "."));
            value = getfield(p, at{:});
        end

        function names = portNames(system, type)
            ports = find_system(system, "SearchDepth", 1, "MatchFilter", @Simulink.match.allVariants, "BlockType", type);
            number = str2double(string(get_param(ports, "Port")));
            names = strings(1, numel(ports));
            names(number) = string(get_param(ports, "Name"));
        end
    end

    methods (Test)
        function grtCodeIsGeneratedForEveryChoice(testCase)
            % Code only, for the whole model (#183: isa of an enum class stopped Coder). The code holds the condition of every
            % choice, and the tunable values k are a field of the parameter struct (#98).
            [licensed, why] = coder_license("simulink");
            testCase.assumeTrue(licensed, why);
            modelEquivalenceTest.close();
            testCase.addTeardown(@() modelEquivalenceTest.close());   % without the changed target
            load_system(testCase.File);
            set_param(testCase.Model, "SystemTargetFile", "grt.tlc");
            set_param(testCase.Model, "GenCodeOnly", "on", "GenerateReport", "off");
            slbuild(testCase.Model);
            folder = fullfile(Simulink.fileGenControl("get", "CodeGenFolder"), testCase.Model + "_grt_rtw");
            source = string(fileread(fullfile(folder, testCase.Model + ".c")));
            for slot = testCase.slots()
                for member = enumeration(variant_sets().x500_L0.(slot.part))'
                    condition = "if (variant_" + slot.part + "_" + string(member) + "()) {";
                    if slot.part == "esc_status" && member == propulsion.EscStatusModel.none   % its output never changes: Coder leaves out the empty branch
                        condition = "variant_esc_status_can() + variant_esc_status_none() == 1";   % the choice still exists: exactly one is active
                    end
                    testCase.verifySubstring(source, condition, "choice in the generated code");
                end
            end
            header = fileread(fullfile(folder, testCase.Model + ".h"));
            parameters = regexp(header, "struct P_" + testCase.Model + "_T_ \{.*?\n\};", "match", "once");
            testCase.verifyNotEmpty(regexp(parameters, "\sk;", "once"), "k in the parameter struct");
        end

        function everySwappablePartIsOneSlot(testCase)
            load_system(testCase.File);
            slots = testCase.slots();
            testCase.verifyEqual(unique([slots.part]'), sort(string(fieldnames(variant_sets().x500_L0))));
            testCase.verifyEqual(sort(modelEquivalenceTest.variants(testCase.Model)), sort([slots.block]'));
            for entry = slots
                part = entry.part;
                slot = testCase.Model + "/" + entry.block;
                for setting = ["VariantControlMode", "expression"; "VariantActivationTime", "startup"; ...
                        "AllowZeroVariantControls", "off"]'
                    testCase.verifyEqual(string(get_param(slot, setting(1))), setting(2), slot + " " + setting(1));
                end
                choices = string(find_system(slot, "SearchDepth", 1, "MatchFilter", @Simulink.match.allVariants, ...
                    "BlockType", "SubSystem"));
                choices = setdiff(choices, slot);
                members = string(enumeration(variant_sets().x500_L0.(part)));
                testCase.verifyEqual(sort(choices), sort(slot + "/" + members), "one choice per level");
                for member = members'
                    choice = slot + "/" + member;
                    testCase.verifyEqual(string(get_param(choice, "VariantControl")), "variant_" + part + "_" + member);
                    testCase.verifyEqual(string(get_param(choice, "TreatAsAtomicUnit")), "on");
                    for type = ["Inport", "Outport"]   % R2025b does not report a different name (D77 rule 6)
                        testCase.verifyEqual(testCase.portNames(choice, type), testCase.portNames(slot, type), choice);
                    end
                    charts = sfroot().find("-isa", "Stateflow.EMChart");
                    charts = charts(startsWith(string({charts.Path}), choice + "/"));
                    testCase.assertNumElements(charts, 1, choice);
                    script = string(charts.Script);
                    set = "p_" + entry.level + " = " + class(variant_sets().x500_L0.(part)) + "." + member + ";";
                    testCase.verifyEqual(count(script, set), 1, choice + " runs its own level");
                    reads = regexp(script, "(?<![\w.])p\." + entry.owner + "(?!\w)", "match");   % the copy line only
                    testCase.verifyNumElements(reads, 1, choice + " takes the level from p nowhere else");
                end
            end
        end

        function everyChoiceHasTheRateOfItsGroup(testCase)
            % Rule 7: one discrete rate inside a choice, inactive ones too; Simulink accepts two.
            load_system(testCase.File);
            feval(testCase.Model, [], [], [], "compile");
            terminate = onCleanup(@() feval(testCase.Model, [], [], [], "term"));
            p = models.firstFlightSetup();
            for slot = testCase.slots()
                path = testCase.Model + "/" + slot.block;
                for member = string(enumeration(variant_sets().x500_L0.(slot.part)))'
                    ts = get_param(path + "/" + member, "CompiledSampleTime");
                    testCase.assertClass(ts, "double", member + " has one rate");
                    testCase.verifyEqual(ts, [p.(slot.rate), 0], "AbsTol", 1e-15, member);
                end
            end
        end

        function selectorFollowsTheParameterSet(testCase)
            % Rule 5: one source, here the levels in config/ (rotor_params, environment_params, body_aero_params) at L0 and in
            % copies at L1 and L2.
            sets = variant_sets();
            for name = ["x500_L0", "x500_L1", "x500_L2"]
                if name ~= "x500_L0", testCase.useCopyAt(sets.(name)); end
                [in, p] = flight_input(testCase.moving(), testCase.File);
                names = string({in.Variables.Name});
                for slot = testCase.slots()
                    testCase.verifyEqual(testCase.level(p, slot), sets.(name).(slot.part));
                    testCase.verifyEqual(in.Variables(names == "variant_" + slot.part).Value.Value, sets.(name).(slot.part));
                end
            end
        end

        function levelOneMatchesRunLoop(testCase)
            % A copy of config/ with every part at x500_L1, the origin at 488 m and 20 K above ISA is the only change; run_loop
            % and the model both read it. The propeller, the motor and the body drag change the flight (no mean wind, so no
            % turbulence). The rotor environment carries the density at the altitude of the start-of-step state above sea
            % level (#119).
            cfg = testCase.moving();
            cfg.initial_state(6) = -5;   % m/s, climbing, so the altitude changes by metres
            hover = run_loop(cfg);
            cfg.initial_state_of_charge = 0.5;
            testCase.useCopyAt(variant_sets().x500_L1, ["env/environment_params.m", """origin_altitude_amsl_m"", 0", ...
                """origin_altitude_amsl_m"", 488"; "env/environment_params.m", """temperature_offset_k"", 0", ...
                """temperature_offset_k"", 20"]);
            environment = environment_params().environment_params;
            testCase.assertEqual(environment.level.atmosphere, env.AtmosphereModel.isaAltitude);
            testCase.assertEqual([environment.origin_altitude_amsl_m, environment.temperature_offset_k], [488 20]);
            [a, ev] = run_loop(cfg);
            b = run_flight(cfg, testCase.File);
            modelEquivalenceTest.verifySplit(testCase, "x500_L1 1 s", a, ev, b, false, [3e-7, 3e-7]);
            % Without a flight sequence run_loop records only these events (as tests/modelAirStartTest.m).
            events = b.signals;
            testCase.verifyTrue(all(a.armed) && all(events.actuator_armed.armed), "armed from the start");
            testCase.verifyFalse(any([a.landed; a.ground_contact; ev.rate_landed; events.vehicle_land_detected.landed; ...
                events.vehicle_land_detected.ground_contact; events.rate_landed.Data; events.in_contact.Data]), "in flight");
            density = events.rotor_environment.air_density_kg_m3;
            testCase.assertEqual(numel(density), size(b.state, 1));
            expected = arrayfun(@(z) env.airDensity(488 - z, environment), b.state(:, 3));
            testCase.verifyEqual(density, expected, "AbsTol", 1e-12);
            testCase.verifyGreaterThan(max(b.state(:, 3)) - min(b.state(:, 3)), 1, "the altitude changes");
            testCase.verifyGreaterThan(max(abs(a.state(end, 1:3) - hover.state(end, 1:3))), 1e-4, "the drag changes the flight");
            telemetry = events.rotor_telemetry;
            p = models.firstFlightSetup();
            steps = 1:numel(b.time_s) - 1;
            voltage = testCase.verifyBattery(events, 0.5, 0);
            testCase.verifyGreaterThan(max(voltage) - min(voltage), 1e-3, "the voltage follows the current");
            % Motor and ESC L1 step by step from the model log: speed before step k, command and voltage give the duty, the
            % currents and the speed after the step (gzFull torque: k_Q omega^2). A swapped or missing input shows here.
            pp = p.propulsion;
            integrator = zeros(1, 4);
            expected = zeros(numel(b.time_s) - 1, 4, 4);
            for k = 1:size(expected, 1)
                for i = 1:4
                    omega = b.rotor_speed_rad_s(k, i);
                    [duty, coasting, integrator(i)] = propulsion.escGovernorStep(b.motor_cmd_rad_s(k, i), omega, integrator(i), ...
                        voltage(k), pp.SIM_GZ_EC_MAX, pp.rotor_moment_coeff_nm_s2, pp.motor, p.dt0);
                    [current, battery] = propulsion.dcMotorCurrent(duty, coasting, voltage(k), omega, pp.motor);
                    expected(k, i, :) = [duty, current, battery, propulsion.dcMotorSpeedStep(omega, duty, coasting, voltage(k), ...
                        pp.rotor_moment_coeff_nm_s2, pp.motor, p.dt0)];
                end
            end
            testCase.verifyEqual(telemetry.esc_duty(steps, 1:4), expected(:, :, 1), "AbsTol", 1e-9);
            testCase.verifyEqual(telemetry.motor_current_a(steps, 1:4), expected(:, :, 2), "AbsTol", 1e-6);
            testCase.verifyEqual(telemetry.battery_current_a(steps, 1:4), expected(:, :, 3), "AbsTol", 1e-6);
            testCase.verifyEqual(b.rotor_speed_rad_s(2:end, :), expected(:, :, 4), "AbsTol", 1e-9);
            testCase.verifyEqual(b.rotor_speed_rad_s, a.rotor_speed_rad_s, "AbsTol", 3e-7);
            testCase.verifyGreaterThan(max(abs(diff(b.rotor_speed_rad_s)), [], "all"), 0.01, "the speeds move");
            % Rotor body L1 from the same speeds: about the vertical axis k_Q omega^2 + J_r domega/dt with the spin sign, no
            % gyroscopic or rolling part. Swapped speeds would turn the sign of the second term.
            spin = [p.rotor.spin_dir];
            change = spin .* (pp.motor.rotor_inertia_kg_m2 * diff(b.rotor_speed_rad_s) / p.dt0);
            moment = events.rotor_wrench.moment_frd_nm(steps, 3:3:12);   % 3x12 as 36 columns
            testCase.verifyEqual(moment, spin .* (pp.rotor_moment_coeff_nm_s2 * b.rotor_speed_rad_s(2:end, :) .^ 2) + change, ...
                "AbsTol", 1e-9);
            testCase.verifyGreaterThan(max(abs(change), [], "all"), 1e-3, "the rotor acceleration acts");
        end

        function levelOneHoverStartsWithoutTransient(testCase)
            % models.loopSetup at L1: governor integrator 0 and the torque of the initial speeds hold a level hover in still
            % air. The first command arrives after 2 ms, so the speeds may change only by rounding until then.
            cfg = testCase.moving();
            cfg.duration_s = 0.01;
            cfg.initial_state = [0; 0; -10; 0; 0; 0; 1; 0; 0; 0; 0; 0; 0];
            cfg.position_sp = [0; 0; -10];
            [~, ic0] = models.firstFlightSetup(cfg);
            testCase.useCopyAt(variant_sets().x500_L1);
            [p, ic] = models.firstFlightSetup(cfg);
            testCase.assertEqual(p.propulsion.level.motor, propulsion.MotorModel.dcMotor);
            testCase.verifyEqual(ic.rotor_speed, ic0.rotor_speed);
            testCase.verifyEqual(ic.rotor_torque(1:4), p.propulsion.rotor_moment_coeff_nm_s2 * ic.rotor_speed(1:4) .^ 2, "RelTol", 1e-12);
            testCase.verifyEqual([ic.rotor_speed(5:12); ic.rotor_torque(5:12)], zeros(16, 1), "Coder takes no NaN in ic");
            testCase.verifyGreaterThan(ic.rotor_telemetry.motor_current_a(1:4), 1);
            log = run_loop(cfg);
            testCase.verifyEqual(log.rotor_speed_rad_s(1:9, :), repmat(ic.rotor_speed(1:4)', 9, 1), "AbsTol", 1e-9);
        end

        function physicalLevelsMatchRunLoopAtAltitude(testCase, physical)
            % Propeller bemt (#60) and advanceRatioTable (#155) 2000 m above sea level: the density reaches the rotors in
            % the loop and in the model, and the initial wrench of models.loopSetup has it too.
            cfg = testCase.moving();
            testCase.useCopyAt(modelVariantTest.physicalSet(physical));
            cfg.environment = environment_params().environment_params;
            cfg.environment.level.atmosphere = env.AtmosphereModel.isaSeaLevel;
            [~, seaIc] = models.firstFlightSetup(cfg);
            sea = run_loop(cfg);
            cfg.environment.level.atmosphere = env.AtmosphereModel.isaAltitude;
            cfg.environment.origin_altitude_amsl_m = 1990;   % the start is 10 m above the origin
            [~, ic] = models.firstFlightSetup(cfg);
            testCase.verifyEqual(ic.force(3) / seaIc.force(3), 1.00649 / 1.225, "RelTol", 1e-5);
            [a, ev] = run_loop(cfg);
            b = run_flight(cfg, testCase.File);
            modelEquivalenceTest.verifySplit(testCase, "propeller " + physical + " 1 s", a, ev, b, false, [3e-7, 3e-7]);
            testCase.verifyTrue(all(b.signals.rotor_telemetry.propeller_model_valid(:, 1:4), "all"));
            testCase.verifyBattery(b.signals, 1, 4 * 1.8e-3);
            testCase.verifyGreaterThan(a.state(end, 3) - sea.state(end, 3), 1e-3, "less lift in thinner air: lower (z down)");
        end

        function airmodesMatchRunLoopAtTheMotorLimit(testCase)
            % MC_AIRMODE 0, 1 and 2 (#318) with a roll and yaw step at low thrust, so that motors reach the lower limit and the
            % three allocations differ. The logged state is that of the logged command.
            cfg = testCase.moving();
            cfg = rmfield(cfg, ["position_control", "position_sp_times_s", "position_sp"]);
            cfg.duration_s = 0.5;
            cfg.initial_state = [0; 0; -100; 0; 0; 0; 1; 0; 0; 0; 0; 0; 0];
            cfg.thrust_sp = [0; 0; -0.12];
            cfg.attitude_sp_times_s = [0 0.1];
            cfg.attitude_sp_q = [[1; 0; 0; 0], frames.quatMultiply(frames.quatFromRotationVector([0; 0; pi / 4]), ...
                frames.quatFromRotationVector([pi / 4; 0; 0]))];
            total = zeros(1, 3);
            for mode = 0:2
                cfg.levels = struct("airmode", alloc.Airmode(mode));
                [a, ev] = run_loop(cfg);
                b = run_flight(cfg, testCase.File);
                modelEquivalenceTest.verifySplit(testCase, "airmode " + mode + " 0.5 s", a, ev, b, false, [3e-7, 3e-7]);
                control = b.signals.control.Data;
                state = b.signals.actuator_saturation.actuator_saturation;
                testCase.assertEqual(size(state), [size(control, 1), 16]);
                for k = 1:size(control, 1)
                    testCase.assertEqual(state(k, :)', alloc.saturationState(control(k, :)').actuator_saturation);
                end
                testCase.verifyTrue(any(state(:, 1:4) == -2, "all"), "a motor reaches the lower limit");
                total(mode + 1) = mean(control, "all");
            end
            testCase.verifyGreaterThan(diff(total), 0.003, "each airmode raises the thrust more than the one before");
        end

        function levelOneStartsInsideTheSpeedLimit(testCase)
            % Every rotor limited to 500 rad/s, below the hover command: state, delays and telemetry start at 500 rad/s.
            cfg = testCase.moving();
            cfg.duration_s = 0.01;
            testCase.useCopyAt(variant_sets().x500_L1, ["vehicle/rotor_params.m", """omega_max_scale"", 1", """omega_max_scale"", 0.5"]);
            [~, ic] = models.firstFlightSetup(cfg);
            testCase.verifyEqual([ic.rotor(1:4).omega_rad_s]', 500 * ones(4, 1));
            testCase.verifyEqual(ic.rotor_speed(1:4), 500 * ones(4, 1));
            testCase.verifyEqual(ic.rotor_telemetry.rotor_speed_rad_s(1:4), 500 * ones(4, 1));
        end

        function speedLimitGivesNoInitialMomentum(testCase)
            % Rotor 1 alone limited to 500 rad/s, level at rest: the initial yaw torque is the propeller torque of the four
            % speeds. The jump to the limit is no acceleration (J_r times the jump over one step would be tens of N m).
            cfg = testCase.moving();
            cfg.initial_state = [0; 0; -10; 0; 0; 0; 1; 0; 0; 0; 0; 0; 0];
            testCase.useCopyAt(variant_sets().x500_L1, ["vehicle/rotor_params.m", "rb.motor_spin_dir(i);", ...
                "rb.motor_spin_dir(i); pRotor(i).omega_max_scale = 1 - 0.5 * (i == 1);"]);
            [p, ic] = models.firstFlightSetup(cfg);
            speed = ic.rotor_speed(1:4);
            testCase.verifyEqual(speed(1), 500);
            testCase.verifyGreaterThan(min(speed(2:4)), 600);
            testCase.verifyEqual(ic.torque(3), p.propulsion.rotor_moment_coeff_nm_s2 * [p.rotor.spin_dir] * speed .^ 2, ...
                "AbsTol", 1e-12);
        end

        function levelOneLogsTheSpeedAtTimeZero(testCase)
            % 20 % more propeller torque than the governor feedforward: the first step slows the rotors, and the first log row
            % still holds the speeds before it.
            cfg = testCase.moving();
            cfg.duration_s = 0.01;
            testCase.useCopyAt(variant_sets().x500_L1, ["vehicle/rotor_params.m", """torque_scale"", 1", """torque_scale"", 1.2"]);
            [~, ic] = models.firstFlightSetup(cfg);
            testCase.verifyEqual(ic.rotor_telemetry.rotor_speed_rad_s(1:4), ic.rotor_speed(1:4));
            speed = run_loop(cfg).rotor_speed_rad_s;
            testCase.verifyEqual(speed(1, :), ic.rotor_speed(1:4)');
            testCase.verifyLessThan(speed(2, :) - speed(1, :), -0.05);
        end

        function drydenWindMatchesRunLoop(testCase)
            % Wind dryden, 5 m/s from the west, with body drag and Propeller gzFull (docs/PLANT_ARCHITECTURE.md 11.4): the
            % same seed gives the same flight in both, another seed another one.
            cfg = testCase.moving();
            testCase.useCopyAt(variant_sets().x500_L1);
            cfg.environment = environment_params().environment_params;
            cfg.environment.wind_ned_m_s = [0; 5; 0];
            [a, ev] = run_loop(cfg);
            b = run_flight(cfg, testCase.File);
            modelEquivalenceTest.verifySplit(testCase, "wind dryden 1 s", a, ev, b, false, [3e-7, 3e-7]);
            steady = cfg;
            steady.environment.level.wind = env.WindModel.steady;
            other = cfg;
            other.seed = 2;
            for changed = {run_loop(steady), run_loop(other)}
                testCase.verifyGreaterThan(max(abs(a.state(end, 1:3) - changed{1}.state(end, 1:3))), 1e-5);
            end
        end

        function groundEffectAndVortexRingInTheModel(testCase)
            % Issue #154: take-off from the ground with both switches on, against run_loop; more lift than without them.
            % The take-off ramp runs from 1.5 s to 4.5 s, so the vehicle leaves the ground in the second half of it.
            cfg = runLoopGoldenTest.firstFlight();
            cfg.duration_s = 4.5;
            rest = cfg.initial_state;
            off = run_loop(cfg);
            testCase.useCopyAt(variant_sets().x500_L0, modelVariantTest.switchedOn(["ground_effect", "vortex_ring"]));
            [a, ev] = run_loop(cfg);
            b = run_flight(cfg, testCase.File);
            modelEquivalenceTest.verifySplit(testCase, "ground effect and vortex ring, take-off 4.5 s", a, ev, b, false, [3e-7, 3e-7]);
            testCase.verifyGreaterThan(max(off.state(:, 3) - a.state(:, 3)), 1e-3, "higher (z down) with ground effect");
            % Thrust over k_F omega^2 at rest on the feet of ground_contact_params, 0.10 m below the origin (the x500 skids:
            % 0.227 m): h_r = 0.10 - 0.000253 (foot depth) + 0.06 = 0.159747 m = 1.1435 R, factor 1 / (1 - 1 / 4.574^2) = 1.0502.
            % The height comes from the initial state, so the value follows the feet.
            hubHeight = 0.06 - rest(3);
            expected = 1 / (1 - (0.1397 / (4 * hubHeight))^2);
            telemetry = b.signals.rotor_telemetry;
            ratio = telemetry.rotor_thrust_n(:, 1) ./ (8.54858e-6 * telemetry.rotor_speed_rad_s(:, 1) .^ 2);
            testCase.verifyEqual(max(ratio), expected, "AbsTol", 1e-3, "at rest on the feet");
            testCase.verifyTrue(all(telemetry.propeller_model_valid(end, 1:4)), "climbing at the end");
            % Descent at 4 m/s from 10 m: inside -2 v_h to -0.5 v_h at hover speed, outside above 1061 rad/s.
            cfg = testCase.moving();
            cfg.duration_s = 0.1;
            cfg.initial_state(4:6) = [0; 0; 4];
            [a, ev] = run_loop(cfg);
            b = run_flight(cfg, testCase.File);
            modelEquivalenceTest.verifySplit(testCase, "vortex ring, descent 0.1 s", a, ev, b, false, [3e-7, 3e-7]);
            telemetry = b.signals.rotor_telemetry;
            testCase.verifyFalse(telemetry.propeller_model_valid(1, 1), "gzHover clears its flag only with vortex_ring");
            % Every step: descent over v_h (v_h = 5.2807 m/s at 700 rad/s, proportional to the speed), 5 % off the bound.
            steps = 1:min(height(telemetry), size(b.state, 1));
            ratio = b.state(steps, 6) ./ (5.2807 / 700 * telemetry.rotor_speed_rad_s(steps, 1:4));
            valid = telemetry.propeller_model_valid(steps, 1:4);
            testCase.verifyGreaterThan(nnz(ratio(2:end, :) > 0.525), 20);
            testCase.verifyFalse(any(valid(ratio > 0.525)), "inside the vortex-ring range");
            testCase.verifyTrue(all(valid(ratio < 0.475)), "outside");
            testCase.verifyEqual(telemetry.rotor_thrust_n(1, 1), 8.54858e-6 * telemetry.rotor_speed_rad_s(1, 1)^2, ...
                "RelTol", 1e-12, "no ground effect at 10 m");
        end

        function motorLagAndCommandDelayInTheModel(testCase)
            % Issue #353: motors with a lag of 35 ms, command 3.25 ms late, against run_loop: position step in the air, 1 s.
            cfg = testCase.moving();
            base = run_loop(cfg);
            cfg.motor_params = "motor_params_lag_35ms";
            onlyLag = run_loop(cfg);
            cfg.command_delay_s = 0.00325;   % 13 steps, no whole number of 2 ms ticks: the block runs every 0.25 ms
            for level = ["x500_L0", "x500_L1"]
                testCase.useCopyAt(variant_sets().(level));
                [a, ev] = run_loop(cfg);
                b = run_flight(cfg, testCase.File);
                modelEquivalenceTest.verifySplit(testCase, "lag 35 ms, delay 3.25 ms, 1 s, " + level, a, ev, b, false, [3e-7, 3e-7]);
                current = b.signals.rotor_telemetry.motor_current_a(:, 1:4);   % which level ran: gzLag has no current
                testCase.verifyEqual(any(current ~= 0, "all"), level == "x500_L1", level);
                if level == "x500_L0", late = a; end
            end
            testCase.verifyGreaterThan(max(abs(onlyLag.rotor_speed_rad_s - base.rotor_speed_rad_s), [], "all"), 1, "the lag acts");
            testCase.verifyGreaterThan(max(abs(late.rotor_speed_rad_s - onlyLag.rotor_speed_rad_s), [], "all"), 1, "the delay acts");
        end

        function imbalanceShakesTheBodyInTheModel(testCase)
            % Issue #153: against run_loop with the switch on. The force on the body swings by up to 4 x 0.078 N.
            cfg = testCase.moving();
            still = run_loop(cfg);
            [~, icStill] = models.firstFlightSetup(cfg);
            testCase.useCopyAt(variant_sets().x500_L0, modelVariantTest.switchedOn("imbalance"));
            % The initial wrench belongs to the angles the loop starts with: one step of turning from zero.
            [p, ic] = models.firstFlightSetup(cfg);
            force = zeros(3, 1);
            for i = 1:4
                pr = p.rotor(i);
                omega = ic.rotor(i).omega_rad_s;
                testCase.verifyEqual(ic.rotor(i).rotor_angle_rad, mod(pr.spin_dir * omega * p.dt0, 2 * pi), "AbsTol", 1e-12);
                force = force + propulsion.imbalanceForce(pr.spin_dir * omega * p.dt0, omega, pr.axis_frd, ...
                    pr.imbalance_mass_kg, pr.imbalance_radius_m, pr.imbalance_phase_rad);
            end
            testCase.verifyGreaterThan(norm(force), 1e-3);
            testCase.verifyEqual(ic.force - icStill.force, force, "AbsTol", 1e-12);
            [a, ev] = run_loop(cfg);
            b = run_flight(cfg, testCase.File);
            modelEquivalenceTest.verifySplit(testCase, "imbalance 1 s", a, ev, b, false, [3e-7, 3e-7]);
            testCase.verifyGreaterThan(max(abs(a.state(:, 4:5) - still.state(:, 4:5)), [], "all"), 1e-5, "the body shakes");
        end

        function fastDescentClearsTheFlagInTheModel(testCase, physical)
            % 8 m/s down is below V_c = -0.5 v_h at every rotor speed (3.8 m/s at 1000 rad/s) and outside the
            % table: the flag of propeller_aero
            % arrives in the telemetry of the model.
            cfg = testCase.moving();
            cfg.duration_s = 0.1;
            cfg.initial_state(6) = 8;
            testCase.useCopyAt(modelVariantTest.physicalSet(physical));
            telemetry = run_flight(cfg, testCase.File).signals.rotor_telemetry;
            speed = telemetry.rotor_speed_rad_s(:, 1:4);
            testCase.verifyEqual(telemetry.propeller_model_valid(:, 1:4), speed < 1);
            testCase.verifyTrue(any(speed >= 1, "all"));
        end

        function fastRestartSwitchesTheLevel(testCase)
            % L0, L1, L2, table, L0 while the model stays compiled equal separate runs, bit for bit (same code, same
            % input). The runs to compare with have their level in p as well, so a level read from p, which stays at L0, would show (D77 rules
            % 1, 4 and 5). They start from the ic of L0: ic.force and ic.torque hold the wrench of the initial state at the level of p, and
            % Fast Restart keeps ic, so in a moving start the first tick (2 ms) would differ.
            stop = @(in) in.setModelParameter("StopTime", "0.2");
            state = @(out) {out.logsout.get("x_k").Values.Data, ...
                squeeze(out.logsout.get("rotor_environment").Values.air_density_kg_m3.Data)};
            [in, p, ic, k0] = flight_input(testCase.moving(), testCase.File);
            hover = state(sim(stop(in)));
            % p goes to the model workspace once: set again under Fast Restart, it is ignored with a warning.
            workspace = get_param(testCase.Model, "ModelWorkspace");
            assignin(workspace, "p", models.tunable(p));
            assignin(workspace, "p_mode", models.pMode(p));
            assignin(workspace, "ic", models.tunableIc(ic));
            assignin(workspace, "k", models.tunable(k0));
            in = stop(Simulink.SimulationInput(testCase.Model));
            sets = variant_sets();
            order = {sets.x500_L0, sets.x500_L1, sets.x500_L2, ...
                modelVariantTest.physicalSet("advanceRatioTable"), sets.x500_L0};
            x = cell(1, 5);
            closeModel = onCleanup(@() modelEquivalenceTest.close());   % without the changed workspace
            set_param(testCase.Model, "FastRestart", "on");
            off = onCleanup(@() set_param(testCase.Model, "FastRestart", "off"));
            for k = 1:5
                run = in;
                for part = string(fieldnames(order{k}))'
                    run = run.setVariable("variant_" + part, Simulink.Parameter(order{k}.(part)));
                end
                out = sim(run);
                testCase.assertEmpty(out.ErrorMessage);
                testCase.verifyEqual(string(get_param(testCase.Model, "SimulationStatus")), "compiled", "still compiled");
                testCase.log(1, sprintf("run %d (%s): initialization %.2f s", k, string(order{k}.propeller), ...
                    out.SimulationMetadata.TimingInfo.InitializationElapsedWallTime));
                x{k} = state(out);
            end
            % No L0 part reads the density: at the other atmosphere level the flight stays the same.
            run = in.setVariable("variant_atmosphere", Simulink.Parameter(env.AtmosphereModel.isaAltitude));
            for part = setdiff(string(fieldnames(sets.x500_L0))', "atmosphere")
                run = run.setVariable("variant_" + part, Simulink.Parameter(sets.x500_L0.(part)));
            end
            out = sim(run);
            testCase.assertEmpty(out.ErrorMessage);
            testCase.verifyEqual(string(get_param(testCase.Model, "SimulationStatus")), "compiled", "still compiled");
            thin = state(out);
            testCase.verifyEqual(thin{1}, hover{1}, "AbsTol", 0);
            testCase.verifyGreaterThan(max(abs(thin{2} - hover{2})), 1e-4);
            clear off closeModel
            runs = {hover, [], [], [], hover};
            for k = 2:4
                testCase.useCopyAt(order{k});
                [in, ~, own] = flight_input(testCase.moving(), testCase.File);
                testCase.verifyNotEqual(own.force, ic.force, "the initial wrench depends on the level");
                runs{k} = state(sim(stop(in).setVariable("ic", models.tunableIc(ic), "Workspace", testCase.Model)));
                testCase.verifyGreaterThan(max(abs(runs{k}{1} - runs{k - 1}{1}), [], "all"), 1e-5, ...
                    "the levels fly differently");
                testCase.verifyGreaterThan(max(abs(runs{k}{2} - hover{2})), 1e-4, "the atmosphere levels give another density");
            end
            testCase.verifyEqual(x, runs);
        end
    end

    methods
        function voltage = verifyBattery(testCase, events, charge, polarizationResistance)
            % Battery of the model from its logged rotor currents, one step late: 5 A h from the given charge, 4 cells, 16 mOhm,
            % and a polarization voltage towards polarizationResistance I with 30 s (0 at level rint).
            p = battery_params().battery_params;
            n = numel(events.state_of_charge.Data) - 1;
            current = sum(events.rotor_telemetry.battery_current_a(1:n, 1:4), 2);
            current = [current(1); current(1:end - 1)];
            charge = charge - [0; cumsum(current(1:end - 1))] * 0.00025 / 18000;
            polarization = zeros(n, 1);
            for k = 2:n
                polarization(k) = polarization(k - 1) * exp(-0.00025 / 30) ...
                    + polarizationResistance * current(k - 1) * (1 - exp(-0.00025 / 30));
            end
            voltage = 4 * interp1(p.ocv_soc_breakpoints, p.ocv_cell_v, charge) - 0.016 * current - polarization;
            testCase.verifyEqual(events.state_of_charge.Data(1:n), charge, "AbsTol", 1e-12);
            testCase.verifyEqual(events.power_bus.bus_voltage_v(1:n), voltage, "AbsTol", 1e-9);
            if polarizationResistance > 0
                testCase.verifyGreaterThan(polarization(end), 1e-4, "the polarization shows above the tolerance");
            end
        end

        function useCopyAt(testCase, set, more)
            % more: further changes, one per row: file under config/, text (once in the file), new text.
            if nargin < 3, more = strings(0, 3); end
            % models.firstFlightSetup finds config/ from its own place, so a copy of it reads the copied config/.
            copy = string(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder);
            copyfile(fullfile(testCase.Root, "config"), fullfile(copy, "config"));
            mkdir(fullfile(copy, "src", "+models"));
            copyfile(fullfile(testCase.Root, "src", "+models", "firstFlightSetup.m"), fullfile(copy, "src", "+models"));
            for change = ["vehicle/rotor_params.m", "propulsion.PropellerModel.gzHover", ...
                    "propulsion.PropellerModel." + string(set.propeller); "vehicle/rotor_params.m", "propulsion.MotorModel.gzLag", ...
                    "propulsion.MotorModel." + string(set.motor); "vehicle/rotor_params.m", ...
                    "propulsion.EscModel.passThrough", "propulsion.EscModel." + string(set.esc); "vehicle/rotor_params.m", ...
                    "propulsion.RotorBodyModel.reactionOnly", "propulsion.RotorBodyModel." + string(set.rotor_body); "env/environment_params.m", ...
                    "env.AtmosphereModel.isaSeaLevel", "env.AtmosphereModel." + string(set.atmosphere); "env/environment_params.m", ...
                    "env.WindModel.steady", "env.WindModel." + string(set.wind); "vehicle/body_aero_params.m", ...
                    "aero.BodyAeroModel.none", "aero.BodyAeroModel." + string(set.body_aero); ...
                    "power/battery_params.m", "power.BatteryModel.idealSource", ...
                    "power.BatteryModel." + string(set.battery); more]'
                file = fullfile(copy, "config", change(1));
                text = string(fileread(file));
                testCase.assertEqual(count(text, change(2)), 1, change(1));
                fid = fopen(file, "w");
                fprintf(fid, "%s", replace(text, change(2), change(3)));
                fclose(fid);
            end
            for folder = ["src", "config/vehicle", "config/env", "config/power"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(copy, folder)));
            end
            testCase.addTeardown(@() clear("rotor_params", "environment_params", "body_aero_params", "power_params", "battery_params"));
        end
    end
end
