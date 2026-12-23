classdef modelDisplayTest < matlab.unittest.TestCase
    % The display conventions of ADR-0006 D78 on the committed model: names, colours, areas, overlays, signal objects,
    % logged names, and units that agree (D53).

    properties (Constant)
        Model = "uav_first_flight"
    end

    methods (TestClassSetup)
        function setUp(testCase)
            root = string(fileparts(fileparts(mfilename("fullpath"))));
            for folder = ["src", "tools"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
            cache = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            previous = Simulink.fileGenControl("getConfig");
            Simulink.fileGenControl("set", "CacheFolder", cache.Folder, "CodeGenFolder", cache.Folder);
            testCase.addTeardown(@() Simulink.fileGenControl("set", "CacheFolder", previous.CacheFolder, ...
                "CodeGenFolder", previous.CodeGenFolder));
            if bdIsLoaded(testCase.Model), close_system(testCase.Model, 0); end
            load_system(fullfile(root, "models", testCase.Model + ".slx"));
            testCase.addTeardown(@() close_system(testCase.Model, 0));
        end
    end

    methods
        function compile(testCase)
            % Compiled port types can be read until the teardown ends the compilation.
            feval(testCase.Model, [], [], [], "compile");
            testCase.addTeardown(@() feval(testCase.Model, [], [], [], "term"));
        end
    end

    methods (Static)
        function paths = blocks()
            % Every block but the hidden content of the MATLAB Function blocks.
            % Inactive variant choices are included.
            paths = string(find_system(modelDisplayTest.Model, "LookUnderMasks", "none", ...
                "MatchFilter", @Simulink.match.allVariants, "Type", "Block"));
            charts = string(find_system(modelDisplayTest.Model, "LookUnderMasks", "none", ...
                "MatchFilter", @Simulink.match.allVariants, "SFBlockType", "MATLAB Function"));
            paths = paths(~arrayfun(@(b) any(startsWith(b, charts + "/")), paths))';
        end

        function yes = isSubsystem(block)
            % A Variant Subsystem counts as a block: it makes the lines at its outputs.
            yes = string(get_param(block, "BlockType")) == "SubSystem" && string(get_param(block, "SFBlockType")) == "NONE" ...
                && string(get_param(block, "Variant")) == "off";
        end

        function yes = inVariant(block)
            % At or below the boundary of a Variant Subsystem.
            slots = string(find_system(modelDisplayTest.Model, "MatchFilter", @Simulink.match.allVariants, ...
                "BlockType", "SubSystem", "Variant", "on"));
            yes = any(startsWith(block, slots + "/"));
        end
    end

    methods (Test)
        function overlaysAreSet(testCase)
            expected = struct("SampleTimeColors", "on", "ShowPortDataTypes", "on", "PortDataTypeDisplayFormat", ...
                "AliasTypeOnly", "ShowPortUnits", "on", "ShowLineDimensions", "off", "SampleTimeAnnotations", "off", ...
                "ShowStorageClass", "off", "ShowDesignRanges", "off", "ShowAllPropagatedSignalLabels", "off");
            for name = string(fieldnames(expected))'
                testCase.verifyEqual(string(get_param(testCase.Model, name)), string(expected.(name)), name);
            end
        end

        function noBlockHasAColourByHand(testCase)
            for block = testCase.blocks()
                testCase.verifyEqual(string(get_param(block, "ForegroundColor")), "black", block);
                expected = "white";
                if ismember(string(get_param(block, "BlockType")), ["Inport", "Outport"]) ...
                        && string(get_param(block, "IsBusElementPort")) == "on"
                    expected = "black";   % the look of a bus element port in the library
                end
                testCase.verifyEqual(string(get_param(block, "BackgroundColor")), expected, block);
            end
        end

        function everyRateGroupHasItsArea(testCase)
            titles = dictionary(["g0", "g1", "g2", "g3"], ["G0 0.25 ms", "G1 2 ms", "G2 4 ms", "G3 20 ms"]);
            areas = find_system(testCase.Model, "MatchFilter", @Simulink.match.allVariants, "FindAll", "on", ...
                "Type", "annotation", "AnnotationType", "area_annotation");
            found = strings(1, 0);
            for block = testCase.blocks()
                group = string(get_param(block, "Name"));
                if ~isKey(titles, group), continue, end
                mine = areas(arrayfun(@(a) string(get_param(a, "Parent")) == string(get_param(block, "Parent")) ...
                    && string(get_param(a, "Name")) == titles(group), areas));
                testCase.assertNumElements(mine, 1, block);
                outer = get_param(mine, "Position");
                inner = get_param(block, "Position");
                testCase.verifyTrue(all(outer(1:2) < inner(1:2)) && all(outer(3:4) > inner(3:4)), block + " inside its area");
                testCase.verifyEqual(string(get_param(mine, "BackgroundColor")), "[0.940000, 0.940000, 0.940000]", "light grey");
                for other = setdiff(areas', mine)
                    if string(get_param(other, "Parent")) ~= string(get_param(block, "Parent")), continue, end
                    p = get_param(other, "Position");
                    apart = p(1) >= outer(3) || p(3) <= outer(1) || p(2) >= outer(4) || p(4) <= outer(2);
                    testCase.verifyTrue(apart, "two areas overlap at " + block);
                end
                for other = setdiff(testCase.blocks(), block)   % no other block of the same canvas touches the area
                    if string(get_param(other, "Parent")) ~= string(get_param(block, "Parent")), continue, end
                    p = get_param(other, "Position");
                    apart = p(1) >= outer(3) || p(3) <= outer(1) || p(2) >= outer(4) || p(4) <= outer(2);
                    testCase.verifyTrue(apart, other + " lies in the area of " + block);
                end
                found(end + 1) = block; %#ok<AGROW>
            end
            testCase.verifyNumElements(areas, numel(found), "no other area");
            testCase.verifyNumElements(found, 6, "scenario g0, vehicle g0 g1, flight_stack g1 g2 g3");
        end

        function everyLineShowsItsName(testCase)
            % A producer names its line; downstream of a subsystem or input port the name propagates, never typed again.
            % The <top level>_log buses are formed at the subsystem output, so they are named there (rule 2).
            set_param(testCase.Model, "SimulationCommand", "update");
            for block = testCase.blocks()
                downstream = testCase.isSubsystem(block) || string(get_param(block, "BlockType")) == "Inport";
                for port = reshape(get_param(block, "PortHandles").Outport, 1, [])
                    if get_param(port, "Line") == -1   % only the choices of a Variant Subsystem and its own ports have no line
                        testCase.assertEqual(string(get_param(get_param(block, "Parent"), "Type")), "block", block);
                        testCase.verifyEqual(string(get_param(get_param(block, "Parent"), "Variant")), "on", block);
                        continue
                    end
                    where = block + "/" + get_param(port, "PortNumber");
                    name = string(get_param(port, "Name"));
                    if downstream && ~endsWith(name, "_log")
                        testCase.verifyEqual(name, "", where);
                        testCase.verifyEqual(string(get_param(port, "ShowPropagatedSignals")), "on", where);
                        testCase.verifyNotEqual(string(get_param(port, "PropagatedSignals")), "", where);
                    else
                        testCase.verifyNotEqual(name, "", where);
                        testCase.verifyEqual(string(get_param(port, "ShowPropagatedSignals")), "off", where);
                    end
                end
            end
        end

        function busesCrossAtBusElementPorts(testCase)
            % Rule 3: a bus crosses a subsystem boundary at a bus element port, any other line at Inport or Outport.
            testCase.compile();
            for block = testCase.blocks()
                type = string(get_param(block, "BlockType"));
                if ~ismember(type, ["Inport", "Outport"]), continue, end
                if testCase.inVariant(block)   % R2025b rejects bus element ports there (D77 rule 6)
                    testCase.verifyEqual(string(get_param(block, "IsBusElementPort")), "off", block);
                    continue
                end
                ports = get_param(block, "PortHandles");
                isLog = contains(get_param(block, "Name"), "_log_");   % one element of a log bus, of any type
                isBus = string(get_param([ports.Inport, ports.Outport], "CompiledBusType")) ~= "NOT_BUS";
                testCase.verifyEqual(string(get_param(block, "IsBusElementPort")) == "on", isBus || isLog, block);
            end
        end

        function linesResolveToTheirSignalObjects(testCase)
            % Rule 6: exactly the producer ports of lines that are neither a bus nor a copy resolve to an object.
            testCase.compile();
            objects = string(fieldnames(models.signalObjects()));
            resolved = strings(0, 1);
            for block = testCase.blocks()
                type = string(get_param(block, "BlockType"));
                producer = ~testCase.isSubsystem(block) && type ~= "Inport" && type ~= "RateTransition" ...
                    && ~testCase.inVariant(block);   % the Variant Subsystem carries the object, not the block in a choice
                for port = reshape(get_param(block, "PortHandles").Outport, 1, [])
                    name = string(get_param(port, "Name"));
                    isBus = string(get_param(port, "CompiledBusType")) ~= "NOT_BUS";
                    expected = producer && ~isBus && ~endsWith(name, "_prev");
                    testCase.verifyEqual(string(get_param(port, "MustResolveToSignalObject")) == "on", expected, ...
                        block + "/" + get_param(port, "PortNumber"));
                    if expected, resolved(end + 1, 1) = name; end %#ok<AGROW>
                end
            end
            testCase.verifyEqual(sort(resolved), sort(objects), "one line per signal object");
        end

        function signalObjectsAreComplete(testCase)
            % No unit only for flags and for the state vectors, which list their units in the description.
            unitless = ["x_k", "x_next", "propeller_model_valid", "in_contact", "rate_landed", "torque_setpoint_achieved", ...
                "sat_pos", "sat_neg", "sequence_taken_off", "sequence_disarmed"];
            objects = models.signalObjects();
            for name = string(fieldnames(objects))'
                testCase.verifyNotEqual(string(objects.(name).Description), "", name);
                testCase.verifyEqual(string(objects.(name).Unit) == "", ismember(name, unitless), name);
            end
        end

        function loggedNameIsTheLineName(testCase)
            % Rule 7: the logged signals, each once, at the port of the block that makes the line.
            expected = ["x_k", "rotor_environment", "rotor_wrench", "rotor_telemetry", "force_frd_n", "torque_frd_nm", ...
                "power_bus", "state_of_charge", "mass_properties", "external_wrench", "vehicle_local_position", "vehicle_attitude", ...
                "vehicle_angular_velocity", "vehicle_acceleration", "in_contact", "torque_sp", "thrust_sp", "control", ...
                "torque_setpoint_achieved", "unallocated_torque", "actuator_motors", "actuator_outputs", ...
                "actuator_outputs_prev_g0", "rate_landed", "sequence_taken_off", "sequence_disarmed", "rates_sp", ...
                "trajectory_setpoint", "actuator_armed", "takeoff_status", "vehicle_attitude_setpoint", "vel_sp", ...
                "vehicle_land_detected"];
            logged = strings(1, 0);
            for block = testCase.blocks()
                for port = reshape(get_param(block, "PortHandles").Outport, 1, [])
                    if string(get_param(port, "DataLogging")) == "on"
                        name = string(get_param(port, "Name"));
                        testCase.verifyEqual(string(get_param(port, "DataLoggingName")), name, block);
                        testCase.verifyFalse(testCase.isSubsystem(block) || string(get_param(block, "BlockType")) == "Inport", ...
                            block + " does not make the line");
                        logged(end + 1) = name; %#ok<AGROW>
                    end
                end
            end
            testCase.verifyEqual(sort(logged), sort(expected));
        end

        function unitsAgree(testCase)
            % D53: a unit conflict or an unknown unit warns while the model compiles.
            testCase.verifyEqual(string(get_param(testCase.Model, "UnitsInconsistencyMsg")), "warning");
            testCase.verifyWarningFree(@() set_param(testCase.Model, "SimulationCommand", "update"));
        end
    end
end
