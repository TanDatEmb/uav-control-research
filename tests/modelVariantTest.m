classdef modelVariantTest < matlab.unittest.TestCase
    % The Variant Subsystems of models/uav_first_flight.slx (issue #152, ADR-0006 D77): structure, one source for the level,
    % each level against tools/run_loop.m, and a switch under Fast Restart. The L0 flight itself is
    % tests/modelEquivalenceTest.m. Tolerance classes of ADR-0006 D60 as in tests/modelAirStartTest.m (1a, 1b, 1d).
    % Needs the project open (bus types and selectors from model_data.sldd).

    properties (Constant)
        Model = "uav_first_flight"
        Slots = struct("propeller", "vehicle/g0/rotor_group/propeller_aero")   % part of tools/variant_sets.m -> block
    end

    properties
        File
        Root
    end

    methods (TestClassSetup)
        function setUp(testCase)
            testCase.Root = string(fileparts(fileparts(mfilename("fullpath"))));
            testCase.File = fullfile(testCase.Root, "models", testCase.Model + ".slx");
            for folder = ["src", "tools", "tests", "config", "config/vehicle", "config/alloc", "config/ctrl", ...
                    "config/estimator", "config/profiles", "config/env", "config/power"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(testCase.Root, folder)));
            end
            cache = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            previous = Simulink.fileGenControl("getConfig");
            Simulink.fileGenControl("set", "CacheFolder", cache.Folder, "CodeGenFolder", cache.Folder);
            testCase.addTeardown(@() Simulink.fileGenControl("set", "CacheFolder", previous.CacheFolder, ...
                "CodeGenFolder", previous.CodeGenFolder));
            testCase.addTeardown(@() modelEquivalenceTest.close());
            modelEquivalenceTest.close();
        end
    end

    methods (Static)
        function cfg = moving()
            % In the air at 3 m/s north and 1 m/s east with roll and yaw rates, 1 s: propeller drag and rolling moment act.
            cfg = struct("duration_s", 1, "profile", "x500_corrected", ...
                "initial_state", [0; 0; -10; 3; 1; 0; 1; 0; 0; 0; 0.1; 0; 0.2], "attitude_control", true, ...
                "thrust_sp", [0; 0; -loopAttitudeStepTest.hoverThrust("x500_corrected")], "position_control", true, ...
                "position_sp_times_s", 0, "position_sp", [1; 0; -10]);
        end

        function names = portNames(system, type)
            ports = find_system(system, "SearchDepth", 1, "MatchFilter", @Simulink.match.allVariants, "BlockType", type);
            number = str2double(string(get_param(ports, "Port")));
            names = strings(1, numel(ports));
            names(number) = string(get_param(ports, "Name"));
        end
    end

    methods (Test)
        function everySwappablePartIsOneSlot(testCase)
            load_system(testCase.File);
            slots = testCase.Slots;
            testCase.verifyEqual(sort(string(fieldnames(slots))), sort(string(fieldnames(variant_sets().x500_L0))));
            testCase.verifyEqual(sort(modelEquivalenceTest.variants(testCase.Model)), sort(string(struct2cell(slots))));
            for part = string(fieldnames(slots))'
                slot = testCase.Model + "/" + slots.(part);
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
                    level = string(regexp(charts.Script, "p_propulsion\.level\." + part + " = [\w.]+\.(\w+);", "tokens", "once"));
                    testCase.verifyEqual(level, member, choice + " runs its own level");
                end
            end
        end

        function selectorFollowsTheParameterSet(testCase)
            % Rule 5: one source. The set of x500_L0 is the level of config/vehicle/rotor_params.m.
            [in, p] = flight_input(testCase.moving(), testCase.File);
            names = string({in.Variables.Name});
            for part = string(fieldnames(testCase.Slots))'
                testCase.verifyEqual(in.Variables(names == "variant_" + part).Value.Value, p.propulsion.level.(part));
                testCase.verifyEqual(variant_sets().x500_L0.(part), p.propulsion.level.(part));
            end
        end

        function gzFullMatchesRunLoop(testCase)
            % A copy of config/ with propeller gzFull is the only change; run_loop and the model both read it.
            cfg = testCase.moving();
            hover = run_loop(cfg);
            testCase.useCopyWithGzFull();
            [a, ev] = run_loop(cfg);
            b = run_flight(cfg, testCase.File);
            modelEquivalenceTest.verifySplit(testCase, "propeller gzFull 1 s", a, ev, b, false, [3e-7, 3e-7]);
            modelEquivalenceTest.verifyEvents(testCase, modelEquivalenceTest.loopEvents(a, ev), ...
                modelEquivalenceTest.modelEvents(b, numel(a.time_s), a.time_s(2)), a.time_s);
            testCase.verifyGreaterThan(max(abs(a.state(end, 1:3) - hover.state(end, 1:3))), 1e-4, "the drag changes the flight");
        end

        function fastRestartSwitchesTheLevel(testCase)
            % L0, L1, L0 without a new compilation equal single runs, bit for bit (D77 rule 1; same code, same input).
            in = flight_input(testCase.moving(), testCase.File);
            in = in.setModelParameter("StopTime", "0.2");
            levels = [propulsion.PropellerModel.gzHover, propulsion.PropellerModel.gzFull, propulsion.PropellerModel.gzHover];
            for k = 1:3
                runs(k) = in.setVariable("variant_propeller", Simulink.Parameter(levels(k))); %#ok<AGROW>
            end
            fast = sim(runs, "UseFastRestart", "on", "ShowProgress", "off");
            set_param(testCase.Model, "FastRestart", "off");
            x = cell(1, 3);
            for k = 1:3
                testCase.assertEmpty(fast(k).ErrorMessage);
                x{k} = fast(k).logsout.get("x_k").Values.Data;
                single = sim(runs(k));
                testCase.verifyEqual(x{k}, single.logsout.get("x_k").Values.Data, string(levels(k)));
            end
            testCase.verifyEqual(x{3}, x{1});
            testCase.verifyNotEqual(x{2}, x{1}, "the other level flies differently");
        end
    end

    methods
        function useCopyWithGzFull(testCase)
            % models.firstFlightSetup finds config/ from its own place, so a copy of it reads the copied config/.
            copy = string(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder);
            copyfile(fullfile(testCase.Root, "config"), fullfile(copy, "config"));
            mkdir(fullfile(copy, "src", "+models"));
            copyfile(fullfile(testCase.Root, "src", "+models", "firstFlightSetup.m"), fullfile(copy, "src", "+models"));
            file = fullfile(copy, "config", "vehicle", "rotor_params.m");
            text = fileread(file);
            old = 'propulsion.PropellerModel.gzHover';
            testCase.assertEqual(count(text, old), 1);
            fid = fopen(file, "w");
            fprintf(fid, "%s", replace(text, old, 'propulsion.PropellerModel.gzFull'));
            fclose(fid);
            for folder = ["src", "config/vehicle"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(copy, folder)));
            end
            testCase.addTeardown(@() clear("rotor_params"));
            testCase.assertEqual(models.firstFlightSetup().propulsion.level.propeller, propulsion.PropellerModel.gzFull);
        end
    end
end
