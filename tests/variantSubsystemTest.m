classdef variantSubsystemTest < matlab.unittest.TestCase
    % Variant Subsystem helpers of the build script (issue #152, ADR-0006 D77): tools/variant_sets.m,
    % tools/variant_selector.m and tools/variant_subsystem.m, on a small model in a temporary folder with the real
    % propeller levels (propulsion.rotorArrayStep). Results are compared bit for bit: same code, same inputs.

    properties (Constant)
        Model = "variant_probe"
        Dt = 0.00025
        Steps = 200
    end

    methods (TestClassSetup)
        function addFolders(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            for folder = ["src", "tools", "icd", "config/vehicle", "config/power"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(fixture.Folder));
            previous = Simulink.fileGenControl("getConfig");
            testCase.addTeardown(@() Simulink.fileGenControl("setConfig", "config", previous));
            Simulink.fileGenControl("set", "CacheFolder", fixture.Folder, "CodeGenFolder", fixture.Folder);
            testCase.addTeardown(@() variantSubsystemTest.closeAll());
            variantSubsystemTest.buildModel();
        end
    end

    methods (Test)
        function setsHoldOneLevelPerPart(testCase)
            sets = variant_sets();
            testCase.verifyEqual(sets.x500_L0.propeller, propulsion.PropellerModel.gzHover);
            testCase.verifyEqual(sets.x500_L1.propeller, propulsion.PropellerModel.gzFull);
            testCase.verifyEqual(sets.x500_L0.atmosphere, env.AtmosphereModel.isaSeaLevel);
            testCase.verifyEqual(sets.x500_L1.atmosphere, env.AtmosphereModel.isaAltitude);
            testCase.verifyEqual(sets.x500_L2, struct("propeller", propulsion.PropellerModel.bemt, ...
                "atmosphere", env.AtmosphereModel.isaAltitude, "wind", env.WindModel.dryden, ...
                "body_aero", aero.BodyAeroModel.quadraticDrag, "motor", propulsion.MotorModel.dcMotor, ...
                "esc", propulsion.EscModel.governor, "battery", power.BatteryModel.thevenin, ...
                "rotor_body", propulsion.RotorBodyModel.momentum, "airmode", alloc.Airmode.disabled, ...
                "esc_status", propulsion.EscStatusModel.can));
            testCase.verifyEqual([sets.x500_L0.esc_status, sets.x500_L1.esc_status], [propulsion.EscStatusModel.can, propulsion.EscStatusModel.can]);
            testCase.verifyEqual([sets.x500_L0.airmode, sets.x500_L1.airmode], [alloc.Airmode.disabled, alloc.Airmode.disabled]);
            testCase.verifyEqual([sets.x500_L0.wind, sets.x500_L1.wind], [env.WindModel.steady, env.WindModel.dryden]);
            testCase.verifyEqual([sets.x500_L0.body_aero, sets.x500_L1.body_aero], ...
                [aero.BodyAeroModel.none, aero.BodyAeroModel.quadraticDrag]);
            testCase.verifyEqual([sets.x500_L0.motor, sets.x500_L1.motor], ...
                [propulsion.MotorModel.gzLag, propulsion.MotorModel.dcMotor]);
            testCase.verifyEqual([sets.x500_L0.esc, sets.x500_L1.esc], ...
                [propulsion.EscModel.passThrough, propulsion.EscModel.governor]);
            testCase.verifyEqual([sets.x500_L0.battery, sets.x500_L1.battery], ...
                [power.BatteryModel.idealSource, power.BatteryModel.rint]);
            testCase.verifyEqual([sets.x500_L0.rotor_body, sets.x500_L1.rotor_body], ...
                [propulsion.RotorBodyModel.reactionOnly, propulsion.RotorBodyModel.momentum]);
            for set = reshape(string(fieldnames(sets)), 1, [])
                testCase.verifyEqual(fieldnames(sets.(set)), fieldnames(sets.x500_L0), set);
                for part = reshape(string(fieldnames(sets.x500_L0)), 1, [])
                    testCase.verifyClass(sets.(set).(part), class(sets.x500_L0.(part)));
                    testCase.verifyTrue(isscalar(sets.(set).(part)) && isa(sets.(set).(part), "Simulink.IntEnumType"));
                end
            end
        end

        function levelNamesDoNotClashInGeneratedCode(testCase)
            % C has one name space for enum members: the same name in two parts stops Simulink Coder, unless the class adds its name (#343).
            names = strings(1, 0);
            for level = struct2cell(variant_sets().x500_L0)'
                members = string(enumeration(level{1}))';
                class_ = metaclass(level{1});
                if any(string({class_.MethodList.Name}) == "addClassNameToEnumNames") && feval(class(level{1}) + ".addClassNameToEnumNames")
                    members = replace(class(level{1}), ".", "_") + "_" + members;   % as Coder writes it: propulsion_EscStatusModel_none
                end
                names = [names, members]; %#ok<AGROW>
            end
            testCase.verifyEqual(sort(names), unique(names));
        end

        function defaultSetEqualsTheConfigLevels(testCase)
            % ADR-0006 D77 rule 5: selector default and config level are the same member.
            level = rotor_params().p_propulsion.level;
            for part = ["propeller", "motor", "esc", "rotor_body"]
                testCase.verifyEqual(variant_sets().x500_L0.(part), level.(part), part);
            end
        end

        function helpersRejectWhatTheRulesForbid(testCase)
            block = variantSubsystemTest.Model + "/rejected";
            testCase.verifyError(@() variant_selector(0, "propeller", "gzHover"), "MATLAB:validators:mustBeA");
            testCase.verifyError(@() variant_selector(0, "propeller", 1), "MATLAB:validators:mustBeA");
            for control = ["(default)", "variant_propeller == 1"]
                testCase.verifyError(@() variant_subsystem(block, "u", "y", ["a", control]), ...
                    "MATLAB:validators:mustBeValidVariableName");
            end
            testCase.verifyError(@() variant_subsystem(block, "u", "y", strings(0, 2)), "MATLAB:validators:mustBeNonempty");
            for repeated = {["a", "c"; "a", "d"], ["a", "c"; "b", "c"]}
                testCase.verifyError(@() variant_subsystem(block, "u", "y", repeated{1}), "variant_subsystem:duplicate");
            end
            testCase.verifyError(@() variant_subsystem(block, "u", "u", ["a", "c"]), "variant_subsystem:duplicate");
            testCase.verifyEqual(getSimulinkBlockHandle(block), -1);   % rejected before the model changes
        end

        function portsKeepTheirOrder(testCase)
            new_system("variant_ports");
            closer = onCleanup(@() close_system("variant_ports", 0));
            variant_subsystem("variant_ports/part", ["b", "a"], ["z", "x", "y"], ["one", "c_one"; "two", "c_two"]);
            variant_subsystem("variant_ports/source", strings(1, 0), "y", ["one", "c_one"]);
            testCase.verifyEmpty(variantSubsystemTest.portNames("variant_ports/source/one", "Inport"));
            for system = "variant_ports/part" + ["", "/one", "/two"]
                testCase.verifyEqual(variantSubsystemTest.portNames(system, "Inport"), ["b", "a"]);
                testCase.verifyEqual(variantSubsystemTest.portNames(system, "Outport"), ["z", "x", "y"]);
            end
        end

        function selectorEntriesFollowTheEnum(testCase)
            dictionary = Simulink.data.dictionary.create('variant_entries.sldd');
            section = getSection(dictionary, "Design Data");
            names = variant_selector(section, "atmosphere", env.AtmosphereModel.isaSeaLevel);
            testCase.verifyEqual(names, ["variant_atmosphere_isaSeaLevel", "variant_atmosphere_isaAltitude"]);
            selector = getValue(getEntry(section, 'variant_atmosphere'));
            testCase.verifyClass(selector, "Simulink.Parameter");
            testCase.verifyEqual(selector.Value, env.AtmosphereModel.isaSeaLevel);
            testCase.verifyEqual(selector.CoderInfo.StorageClass, 'Auto');
            members = enumeration("env.AtmosphereModel");
            for k = 1:numel(names)
                expression = getValue(getEntry(section, char(names(k))));
                testCase.verifyClass(expression, "Simulink.VariantExpression");
                testCase.verifyEqual(string(expression.Condition), "variant_atmosphere == " + int32(members(k)));
            end
        end

        function subsystemFollowsTheRules(testCase)
            block = variantSubsystemTest.Model + "/propeller";
            testCase.verifyEqual(get_param(block, "Variant"), 'on');
            testCase.verifyEqual(get_param(block, "VariantControlMode"), 'expression');
            testCase.verifyEqual(get_param(block, "VariantActivationTime"), 'startup');
            testCase.verifyEqual(get_param(block, "AllowZeroVariantControls"), 'off');
            members = reshape(string(enumeration("propulsion.PropellerModel")), 1, []);
            choices = find_system(block, "SearchDepth", 1, "MatchFilter", @Simulink.match.allVariants, "BlockType", "SubSystem");
            testCase.verifyEqual(sort(reshape(string(choices), 1, [])), sort([block, block + "/" + members]));
            for member = members
                choice = block + "/" + member;
                testCase.verifyEqual(get_param(choice, "TreatAsAtomicUnit"), 'on');
                testCase.verifyEqual(string(get_param(choice, "VariantControl")), "variant_propeller_" + member);
                for type = ["Inport", "Outport"]
                    testCase.verifyEqual(variantSubsystemTest.portNames(choice, type), ...
                        variantSubsystemTest.portNames(block, type));
                end
            end
        end

        function eachChoiceEqualsItsLevelInMatlab(testCase)
            for level = reshape(enumeration("propulsion.PropellerModel"), 1, [])
                out = sim(variantSubsystemTest.input(level));
                testCase.verifyEqual(variantSubsystemTest.wrench(out), variantSubsystemTest.reference(level), string(level));
            end
        end

        function dictionaryDefaultIsL0(testCase)
            out = sim(Simulink.SimulationInput(variantSubsystemTest.Model));
            testCase.verifyEqual(variantSubsystemTest.wrench(out), ...
                variantSubsystemTest.reference(propulsion.PropellerModel.gzHover));
        end

        function fastRestartSwitchEqualsFreshRuns(testCase)
            levels = [propulsion.PropellerModel.gzHover, propulsion.PropellerModel.gzFull, propulsion.PropellerModel.gzHover];
            fresh = arrayfun(@(level) variantSubsystemTest.wrench(sim(variantSubsystemTest.input(level))), levels);
            in = arrayfun(@variantSubsystemTest.input, levels);
            restoreMode = onCleanup(@() set_param(variantSubsystemTest.Model, "FastRestart", "off"));
            out = sim(in, "UseFastRestart", "on", "ShowProgress", "off");
            testCase.assertEqual(string({out.ErrorMessage}), ["", "", ""]);
            for k = 1:3
                testCase.verifyEqual(variantSubsystemTest.wrench(out(k)), fresh(k), "run " + k);
            end
            testCase.verifyNotEqual(fresh(2), fresh(1));
            clear restoreMode
        end

        function valueWithoutChoiceIsAnError(testCase)
            in = setVariable(Simulink.SimulationInput(variantSubsystemTest.Model), "variant_propeller", ...
                Simulink.Parameter(int32(99)));
            testCase.verifyError(@() sim(in), "Simulink:blocks:VariantNoVariants");
        end
    end

    methods (Static)
        function closeAll()
            if bdIsLoaded(variantSubsystemTest.Model), close_system(variantSubsystemTest.Model, 0); end
            for file = [variantSubsystemTest.Model, "variant_entries"]
                Simulink.data.dictionary.closeAll(char(file + ".sldd"), "-discard");
            end
        end

        function names = portNames(system, type)
            % In port order.
            blocks = find_system(system, "SearchDepth", 1, "MatchFilter", @Simulink.match.allVariants, "BlockType", type);
            if isempty(blocks), names = strings(1, 0); return, end
            numbers = str2double(string(get_param(blocks, "Port")));
            [~, order] = sort(numbers);
            names = reshape(string(get_param(blocks(order), "Name")), 1, []);
        end

        function in = input(level)
            in = setVariable(Simulink.SimulationInput(variantSubsystemTest.Model), "variant_propeller", ...
                Simulink.Parameter(level));
        end

        function w = wrench(out)
            % The whole RotorWrench bus over time; the slots of absent rotors are NaN and compare as equal.
            values = out.logsout.get("rotor_wrench").Values;
            for field = reshape(string(fieldnames(values)), 1, [])
                w.(field) = values.(field).Data;
            end
        end

        function p = parameters()
            entries = rotor_params();
            p = struct("rotor", entries.p_rotor, "propulsion", entries.p_propulsion, "dt", variantSubsystemTest.Dt);
            p.environment = struct("air_density_kg_m3", 1.225, "air_velocity_frd_m_s", [5; -2; 1], ...
                "body_rates_frd_rad_s", [0.3; -0.2; 0.1], "height_agl_m", 10, "down_axis_frd", [0; 0; 1]);
            p.power = power_params().power_params;
            p.command = [700; 650; 720; 690; zeros(12, 1)];   % rad/s
        end

        function w = reference(level)
            p = variantSubsystemTest.parameters();
            p.propulsion.level.propeller = level;
            s = propulsion.rotorArrayStepInit(p.rotor, 0);
            w = struct("force_frd_n", zeros(3, 12, variantSubsystemTest.Steps + 1), ...
                "moment_frd_nm", zeros(3, 12, variantSubsystemTest.Steps + 1));
            for k = 1:variantSubsystemTest.Steps + 1
                [bus, ~, s] = propulsion.rotorArrayStep(p.command, s, p.environment, p.power, p.rotor, p.propulsion, p.dt);
                w.force_frd_n(:, :, k) = bus.force_frd_n;
                w.moment_frd_nm(:, :, k) = bus.moment_frd_nm;
            end
        end

        function buildModel()
            % Constants -> Variant Subsystem "propeller" (one choice per level) -> Terminator.
            name = variantSubsystemTest.Model;
            dictionary = Simulink.data.dictionary.create(char(name + ".sldd"));
            section = getSection(dictionary, "Design Data");
            buses = icd_buses();
            for bus = ["RotorEnvironment", "RotorWrench"]
                addEntry(section, char(bus), buses.(bus));
            end
            controls = variant_selector(section, "propeller", propulsion.PropellerModel.gzHover);
            saveChanges(dictionary);
            close(dictionary);

            new_system(name);
            set_param(name, "DataDictionary", name + ".sldd", "EnableAccessToBaseWorkspace", "off", ...
                "Solver", "FixedStepDiscrete", "SolverType", "Fixed-step", "FixedStep", "p.dt", ...
                "StopTime", string(variantSubsystemTest.Steps) + " * p.dt", "DefaultParameterBehavior", "Inlined", ...
                "SaveFormat", "Dataset", "AlgebraicLoopMsg", "error", "UnitsInconsistencyMsg", "none");
            workspace = get_param(name, "ModelWorkspace");
            p = variantSubsystemTest.parameters();
            assignin(workspace, "p", p);
            assignin(workspace, "s0", propulsion.rotorArrayStepInit(p.rotor, 0));

            block = name + "/propeller";
            members = string(enumeration("propulsion.PropellerModel"))';
            variant_subsystem(block, ["command", "rotor_environment"], "rotor_wrench", [members; controls]');
            for member = members
                choice = block + "/" + member;
                variantSubsystemTest.stepBlock(choice + "/step", member);
                add_line(choice, "command/1", "step/1");
                add_line(choice, "rotor_environment/1", "step/2");
                add_line(choice, "step/1", "rotor_wrench/1");
            end
            add_block("built-in/Constant", name + "/command", "Value", "p.command", "SampleTime", "p.dt");
            add_block("built-in/Constant", name + "/environment", "Value", "p.environment", ...
                "OutDataTypeStr", "Bus: RotorEnvironment", "SampleTime", "p.dt");
            add_block("built-in/Terminator", name + "/end");
            add_line(name, "command/1", "propeller/1");
            add_line(name, "environment/1", "propeller/2");
            add_line(name, "propeller/1", "end/1");
            ports = get_param(block, "PortHandles");
            set_param(ports.Outport(1), "DataLogging", "on", "DataLoggingNameMode", "Custom", ...
                "DataLoggingName", "rotor_wrench");
            save_system(name);
        end

        function stepBlock(path, member)
            add_block("simulink/User-Defined Functions/MATLAB Function", path);
            chart = sfroot().find("-isa", "Stateflow.EMChart", "Path", char(path));
            chart.Script = char(join([
                "function rotor_wrench = step(command, rotor_environment)"
                "persistent s"
                "if isempty(s)"
                "    s = s0;"
                "end"
                "pp = p.propulsion;"
                "pp.level.propeller = propulsion.PropellerModel." + member + ";   % the level of this choice (D77 rule 5)"
                "[rotor_wrench, ~, s] = propulsion.rotorArrayStep(command, s, rotor_environment, p.power, p.rotor, pp, p.dt);"
                "end"], newline));
            chart.ChartUpdate = "DISCRETE";
            chart.SampleTime = 'p.dt';
            output = chart.find("-isa", "Stateflow.Data", "Scope", "Output");
            output.DataType = 'Bus: RotorWrench';
            for name = ["p", "s0"]
                data = chart.find("-isa", "Stateflow.Data", "Name", char(name));
                if isempty(data)
                    data = Stateflow.Data(chart);
                    data.Name = char(name);
                end
                data.Scope = "Parameter";
                data.Tunable = false;
            end
        end
    end
end
