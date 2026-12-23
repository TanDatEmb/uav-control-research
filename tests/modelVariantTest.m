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

        function slots = slots()
            % One struct per swappable row of the schedule: part, level (field of p), owner (its first name), block, rate field.
            rows = models.firstFlightSchedule();
            rows = rows([rows.level] ~= "");
            slots = struct("part", {}, "level", {}, "owner", {}, "block", {}, "rate", {});
            for row = rows
                names = split(row.level, ".");
                slots(end + 1) = struct("part", names(end), "level", row.level, "owner", names(1), ...
                    "block", row.scope + "/" + row.block, "rate", "dt" + regexp(row.scope, "(?<=/g)\d", "match", "once")); %#ok<AGROW>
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
            testCase.assumeTrue(license("test", "MATLAB_Coder") == 1, "MATLAB Coder needed");
            testCase.assumeTrue(license("test", "Real-Time_Workshop") == 1 && license("checkout", "Real-Time_Workshop"), "Simulink Coder needed");
            modelEquivalenceTest.close();
            testCase.addTeardown(@() modelEquivalenceTest.close());   % without the changed target
            load_system(testCase.File);
            set_param(testCase.Model, "SystemTargetFile", "grt.tlc");
            set_param(testCase.Model, "GenCodeOnly", "on", "GenerateReport", "off");
            % Coder supports no NaN in a tunable struct: without ic.rotor_telemetry, whose unused slots are NaN. No block reads it.
            workspace = get_param(testCase.Model, "ModelWorkspace");
            ic = getVariable(workspace, "ic").Value;
            assignin(workspace, "ic", models.tunable(rmfield(ic, "rotor_telemetry")));
            slbuild(testCase.Model);
            folder = fullfile(Simulink.fileGenControl("get", "CodeGenFolder"), testCase.Model + "_grt_rtw");
            source = string(fileread(fullfile(folder, testCase.Model + ".c")));
            for slot = testCase.slots()
                for member = enumeration(variant_sets().x500_L0.(slot.part))'
                    testCase.verifySubstring(source, "if (variant_" + slot.part + "_" + string(member) + "()) {", "choice in the generated code");
                end
            end
            header = fileread(fullfile(folder, testCase.Model + ".h"));
            parameters = regexp(header, "struct P_" + testCase.Model + "_T_ \{.*?\n\};", "match", "once");
            testCase.verifyNotEmpty(regexp(parameters, "\sk;", "once"), "k in the parameter struct");
        end

        function everySwappablePartIsOneSlot(testCase)
            load_system(testCase.File);
            slots = testCase.slots();
            testCase.verifyEqual(sort([slots.part]'), sort(string(fieldnames(variant_sets().x500_L0))));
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
            % and the model both read it. The propeller and the body drag change the flight (no mean wind, so no turbulence).
            % The rotor environment carries the density at the altitude of the start-of-step state above sea level (#119).
            cfg = testCase.moving();
            cfg.initial_state(6) = -5;   % m/s, climbing, so the altitude changes by metres
            hover = run_loop(cfg);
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
            testCase.verifyGreaterThan(a.state(end, 3) - sea.state(end, 3), 1e-3, "less lift in thinner air: lower (z down)");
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
            % input). The runs to compare with have their level in p as well, so a level read from the inlined p would show (D77 rules
            % 1, 4 and 5). They start from the ic of L0: ic.force and ic.torque hold the wrench of the initial state at the level of p, and
            % Fast Restart keeps ic, so in a moving start the first tick (2 ms) would differ.
            stop = @(in) in.setModelParameter("StopTime", "0.2");
            state = @(out) {out.logsout.get("x_k").Values.Data, ...
                squeeze(out.logsout.get("rotor_environment").Values.air_density_kg_m3.Data)};
            [in, p, ic, k0] = flight_input(testCase.moving(), testCase.File);
            hover = state(sim(stop(in)));
            % p goes to the model workspace once: set again under Fast Restart, it is ignored with a warning.
            workspace = get_param(testCase.Model, "ModelWorkspace");
            assignin(workspace, "p", p);
            assignin(workspace, "ic", models.tunable(ic));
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
                runs{k} = state(sim(stop(in).setVariable("ic", models.tunable(ic), "Workspace", testCase.Model)));
                testCase.verifyGreaterThan(max(abs(runs{k}{1} - runs{k - 1}{1}), [], "all"), 1e-5, ...
                    "the propeller levels fly differently");
                testCase.verifyGreaterThan(max(abs(runs{k}{2} - hover{2})), 1e-4, "the atmosphere levels give another density");
            end
            testCase.verifyEqual(x, runs);
        end
    end

    methods
        function useCopyAt(testCase, set, more)
            % models.firstFlightSetup finds config/ from its own place, so a copy of it reads the copied config/.
            % more: further replacements, one row [file, old, new] each.
            if nargin < 3, more = strings(0, 3); end
            copy = string(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder);
            copyfile(fullfile(testCase.Root, "config"), fullfile(copy, "config"));
            mkdir(fullfile(copy, "src", "+models"));
            copyfile(fullfile(testCase.Root, "src", "+models", "firstFlightSetup.m"), fullfile(copy, "src", "+models"));
            for change = [more; "vehicle/rotor_params.m", "propulsion.PropellerModel.gzHover", ...
                    "propulsion.PropellerModel." + string(set.propeller); "env/environment_params.m", ...
                    "env.AtmosphereModel.isaSeaLevel", "env.AtmosphereModel." + string(set.atmosphere); "env/environment_params.m", ...
                    "env.WindModel.steady", "env.WindModel." + string(set.wind); "vehicle/body_aero_params.m", ...
                    "aero.BodyAeroModel.none", "aero.BodyAeroModel." + string(set.body_aero)]'
                file = fullfile(copy, "config", change(1));
                text = string(fileread(file));
                testCase.assertEqual(count(text, change(2)), 1, change(1));
                fid = fopen(file, "w");
                fprintf(fid, "%s", replace(text, change(2), change(3)));
                fclose(fid);
            end
            for folder = ["src", "config/vehicle", "config/env"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(copy, folder)));
            end
            testCase.addTeardown(@() clear("rotor_params", "environment_params", "body_aero_params"));
        end
    end
end
