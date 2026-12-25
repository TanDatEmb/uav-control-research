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
            cache = sharedFlight.cache();
            previous = Simulink.fileGenControl("getConfig");
            Simulink.fileGenControl("set", "CacheFolder", cache, "CodeGenFolder", cache);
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
            paths = string(find_system(modelDisplayTest.Model, "LookUnderMasks", "graphical", ...
                "MatchFilter", @Simulink.match.allVariants, "Type", "Block"));
            charts = string(find_system(modelDisplayTest.Model, "LookUnderMasks", "graphical", ...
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
            expected = struct("SampleTimeColors", "off", "ShowPortDataTypes", "off", "PortDataTypeDisplayFormat", ...
                "AliasTypeOnly", "ShowPortUnits", "off", "ShowLineDimensions", "off", "SampleTimeAnnotations", "off", ...
                "ShowStorageClass", "off", "ShowDesignRanges", "off", "ShowAllPropagatedSignalLabels", "off");
            for name = string(fieldnames(expected))'
                testCase.verifyEqual(string(get_param(testCase.Model, name)), string(expected.(name)), name);
            end
        end

        function colourMeansTheRole(testCase)
            % Rule 4 on this branch: software blue, physics orange, experiment green, display grey; helper blocks stay white.
            % The top page, the flight software and the vehicle have the colours of ADR-0008 (K1, K4, TC);
            % the rest keeps the first ones until each page is laid out.
            exact = @(hex) string(sprintf("[%.6f, %.6f, %.6f]", sscanf(extractAfter(hex, 1), "%2x") / 255));
            colours = dictionary(["flight_stack", "vehicle", "scenario", "monitor", "flight_analysis", "settings"], ...
                [exact("#DDEBF7"), exact("#FBE5D6"), "[0.900000, 0.950000, 0.890000]", ...
                "[0.930000, 0.930000, 0.950000]", "[0.930000, 0.930000, 0.950000]", "[0.930000, 0.930000, 0.950000]"]);
            top = dictionary(["flight_stack", "vehicle", "scenario", "monitor", "flight_analysis", "settings"], ...
                ["#DDEBF7", "#FBE5D6", "#E2F0D9", "#EDEDED", "#EDEDED", "#EDEDED"]);
            electrical = ["battery", "battery_current_sum", "esc", "motor_electrical"];   % K1: physics by its domain, the rest mechanical
            air = ["wind", "air_density", "rotor_environment_step", "body_aero", "propeller_aero", "ground_effect", "vortex_ring"];
            tags = dictionary(["trajectory_setpoint", "vehicle_attitude_setpoint", "thrust_sp", ...                 % setpoints
                "vehicle_local_position", "vehicle_acceleration", "vehicle_attitude", "vehicle_angular_velocity", ...   % estimates
                "actuator_armed", "vehicle_land_detected", "sat_pos"], ...                                              % status flags
                [repmat("#BDD7EE", 1, 3), repmat("#C6E0B4", 1, 4), repmat("#FFE699", 1, 3)]);
            truth = testCase.Model + "/" + ["flight_stack/estimator", "flight_stack/estimator/estimator", "vehicle/wind_and_truth/truth_publisher"];   % K4: the one path of the truth (ADR-0004)
            testCase.assertTrue(all(ismember(truth, testCase.blocks())), "the truth path is not where this test looks");
            below = testCase.blocks(); below = regexprep(below(startsWith(below, testCase.Model + "/vehicle/")), ".*/", "");
            testCase.assertTrue(all(ismember([electrical, air], below)), "a block with a domain colour is not on the vehicle pages");
            for block = testCase.blocks()
                type = string(get_param(block, "BlockType"));
                if ismember(type, ["CustomCallbackButton", "CustomTuningWebBlock", "CustomWebBlock", "DashboardScope", "LampBlock"])
                    continue   % Dashboard blocks have their own look
                end
                border = "black";
                if ismember(block, truth), border = exact("#C0504D"); end
                testCase.verifyEqual(string(get_param(block, "ForegroundColor")), border, block);
                parts = split(block, "/");
                if type == "SubSystem" && ~testCase.inVariant(block)
                    expected = colours(parts(2));
                    if numel(parts) == 2
                        expected = exact(top(parts(2)));
                    elseif parts(2) == "vehicle" && ismember(parts(end), electrical)
                        expected = exact("#FFF2CC");
                    elseif parts(2) == "vehicle" && ismember(parts(end), air)
                        expected = exact("#F2EBDD");
                    end
                elseif ismember(type, ["Inport", "Outport"]) && string(get_param(block, "IsBusElementPort")) == "on"
                    expected = "black";   % the look of a bus element port in the library
                elseif type == "SubSystem"
                    continue   % inside a choice
                elseif ismember(type, ["Goto", "From"])
                    expected = "[0.930000, 0.950000, 0.970000]";   % a named tag: light, so that it reads as a wire
                    if parts(2) == "flight_stack", expected = exact(tags(string(get_param(block, "GotoTag")))); end
                    if parts(2) == "vehicle"   % physics and truth, but for these
                        expected = exact("#EAD1DC"); tag = string(get_param(block, "GotoTag"));
                        if tag == "mass_properties", expected = exact("#D9D9D9"); end
                        if ismember(tag, ["propeller_level_valid", "propeller_model_valid"]), expected = exact("#FFE699"); end
                    end
                else
                    expected = "white";
                end
                testCase.verifyEqual(string(get_param(block, "BackgroundColor")), expected, block);
            end
        end

        function everyRateGroupSaysItsPeriod(testCase)
            % Rule 4 on this branch: the page has the name of its task, its heading gives the period, filled in from p (rule 9).
            groups = ["scenario/g0", "scenario/g1", "vehicle/g0", "vehicle/g1"];
            pages = models.pagePath(groups);
            stack = ["estimator", "mode_and_mission", "position_loop", "attitude_loop", "rate_loop", "allocation_and_output"];
            pages = [pages, "flight_stack/" + stack]; groups = [groups, "flight_stack/g" + [1 3 3 2 1 1]];
            p = models.firstFlightSetup();
            for i = 1:numel(groups)
                group = groups(i); page = testCase.Model + "/" + pages(i);
                notes = find_system(page, "SearchDepth", 1, "FindAll", "on", "Type", "annotation");
                text = strjoin(regexprep(string(get_param(notes, "Text")), "<style.*?</style>|<[^>]*>", ""), " ");
                testCase.verifySubstring(text, "every " + 1000 * p.("dt" + extractAfter(group, "/g")) + " ms", page);
            end
        end

        function areasOfTheFlightSoftwareShowTheirRate(testCase)
            % K2 of ADR-0008: one area round each block of the flight software; label and colour come from its rate (#246).
            p = models.firstFlightSetup(); page = testCase.Model + "/flight_stack";
            names = ["Estimator", "Mode and mission", "Position loop", "Attitude loop", "Rate loop", "Allocation and output"];
            blocks = ["estimator", "mode_and_mission", "position_loop", "attitude_loop", "rate_loop", "allocation_and_output"];
            steps = [p.dt1, p.dt3, p.dt3, p.dt2, p.dt1, p.dt1];
            fills = dictionary([p.dt1, p.dt2, p.dt3], ["#CCE2F7", "#DBEAFA", "#E8F2FC"]);
            areas = find_system(page, "SearchDepth", 1, "FindAll", "on", "Type", "annotation", "AnnotationType", "area_annotation");
            testCase.assertNumElements(areas, 6);
            texts = string(get_param(areas, "Text"));
            for i = 1:6
                label = names(i) + sprintf("  %s  %g Hz  %s  %g ms", char(183), 1 / steps(i), char(183), 1000 * steps(i));
                area = areas(texts == label);
                testCase.assertNumElements(area, 1, label);
                testCase.verifyEqual(string(get_param(area, "BackgroundColor")), string(sprintf("[%.6f, %.6f, %.6f]", ...
                    sscanf(extractAfter(fills(steps(i)), 1), "%2x") / 255)), label);
                a = get_param(area, "Position"); b = get_param(page + "/" + blocks(i), "Position");
                testCase.verifyTrue(all(a(1:2) < b(1:2)) && all(a(3:4) > b(3:4)), label + " holds its block");
                gap = cell2mat(get_param(areas(areas ~= area), "Position"));
                testCase.verifyTrue(all(gap(:, 1) >= a(3) | gap(:, 3) <= a(1) | gap(:, 2) >= a(4) | gap(:, 4) <= a(2)), label + " overlaps no other area");
            end
        end

        function noBlocksOverlap(testCase)
            % Blocks of one page lie apart, on every level.
            blocks = testCase.blocks();
            parents = string(get_param(cellstr(blocks), "Parent"))';
            for page = unique(parents)
                mine = blocks(parents == page);
                p = cell2mat(get_param(cellstr(mine'), "Position"));
                for i = 1:numel(mine)
                    for j = i + 1:numel(mine)
                        apart = p(i, 1) >= p(j, 3) || p(j, 1) >= p(i, 3) || p(i, 2) >= p(j, 4) || p(j, 2) >= p(i, 4);
                        testCase.verifyTrue(apart, mine(i) + " and " + mine(j));
                    end
                end
            end
        end

        function everyLineShowsItsName(testCase)
            % A producer names its line; downstream of a subsystem or input port the name propagates, never typed again.
            % The port names of the blocks show it, so the lines carry no second label (rule 1 on this branch).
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
                    if string(get_param(block, "BlockType")) == "From"   % the tag shows the name of the signal it carries
                        goto = find_system(get_param(block, "Parent"), "SearchDepth", 1, "LookUnderMasks", "graphical", ...
                            "MatchFilter", @Simulink.match.allVariants, "BlockType", "Goto", "GotoTag", get_param(block, "GotoTag"));
                        testCase.assertNumElements(goto, 1, where);
                        source = get_param(get_param(get_param(goto{1}, "PortHandles").Inport, "Line"), "SrcPortHandle");
                        carried = [string(get_param(source, "Name")), string(get_param(source, "PropagatedSignals"))];
                        testCase.verifyTrue(ismember(string(get_param(block, "GotoTag")), regexprep(carried, "_g\d$", "")), where + " carries " + strjoin(carried, " "));
                        continue
                    end
                    testCase.verifyEqual(string(get_param(port, "ShowPropagatedSignals")), "off", where);
                    if downstream
                        testCase.verifyEqual(name, "", where);
                        isPage = string(get_param(block, "Parent")) == testCase.Model + "/monitor";   % hands whole buses on
                        if string(get_param(port, "PropagatedSignals")) == "" && ~isPage   % a bus formed at the boundary: its port has the name
                            inner = string(find_system(block, "SearchDepth", 1, "LookUnderMasks", "graphical", ...
                                "BlockType", "Outport", "Port", string(get_param(port, "PortNumber"))));
                            testCase.verifyNotEmpty(inner, where);
                            for b = inner', testCase.verifyEqual(string(get_param(b, "IsBusElementPort")), "on", where); end
                        end
                    else
                        testCase.verifyNotEqual(name, "", where);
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
                if startsWith(block, testCase.Model + "/monitor/")   % the page hands both buses on; signals takes the elements
                    inside = startsWith(block, testCase.Model + "/monitor/signals/");
                    testCase.verifyEqual(string(get_param(block, "IsBusElementPort")) == "on", inside, block);
                    continue
                end
                ports = get_param(block, "PortHandles");
                isTop = count(block, "/") == 2;   % the top level has one bus per connection; this is one element of it, of any type
                isBus = string(get_param([ports.Inport, ports.Outport], "CompiledBusType")) ~= "NOT_BUS";
                testCase.verifyEqual(string(get_param(block, "IsBusElementPort")) == "on", isBus || isTop, block);
            end
        end

        function linesResolveToTheirSignalObjects(testCase)
            % Rule 6: exactly the producer ports of lines that are neither a bus nor a copy resolve to an object.
            testCase.compile();
            objects = string(fieldnames(models.signalObjects()));
            resolved = strings(0, 1);
            for block = testCase.blocks()
                type = string(get_param(block, "BlockType"));
                producer = ~testCase.isSubsystem(block) && ~ismember(type, ["Inport", "RateTransition", "From"]) ...
                    && ~testCase.inVariant(block) ...   % the Variant Subsystem carries the object, not the block in a choice
                    && ~startsWith(block, testCase.Model + "/monitor/");   % values of the display have none
                for port = reshape(get_param(block, "PortHandles").Outport, 1, [])
                    name = string(get_param(port, "Name"));
                    isBus = string(get_param(port, "CompiledBusType")) ~= "NOT_BUS";
                    isCopy = type == "UnitDelay" && name ~= "x_k";   % a delayed copy has the name of its signal; x_k is the delay of x_next
                    expected = producer && ~isBus && ~isCopy;
                    testCase.verifyEqual(string(get_param(port, "MustResolveToSignalObject")) == "on", expected, ...
                        block + "/" + get_param(port, "PortNumber"));
                    if expected, resolved(end + 1, 1) = name; end %#ok<AGROW>
                end
            end
            testCase.verifyEqual(sort(resolved), sort(objects), "one line per signal object");
        end

        function noNameShowsACopySuffix(testCase)
            % Owner, 2026-12-25 (#281): a copy behind a Unit Delay or a Rate Transition has the plain name of its signal. The names in
            % the code (inputs of the functions) and the log keys stay.
            both = testCase.Model + "/flight_stack/mode_and_mission/vehicle_land_detected_in";
            suffix = regexpPattern("(_prev|_g[0-3])(?![A-Za-z0-9])");
            % The exception is the name of this port: Simulink refuses two ports of one name on a page. The block around it shows the plain name.
            testCase.verifyTrue(ismember(both, testCase.blocks()), "the exception is not needed any more");
            for block = testCase.Model + "/flight_stack/mode_and_mission"
                label = "port_label('input', 5, 'vehicle_land_detected')";
                testCase.verifySubstring(string(get_param(block, "MaskDisplay")), label, block);
                testCase.verifyEqual(string({get_param(block, "Mask"), get_param(block, "MaskIconOpaque")}), ["on", "opaque"], block);
                ports = get_param(block, "PortHandles");
                testCase.verifyEqual(count(string(get_param(block, "MaskDisplay")), "port_label("), numel([ports.Inport, ports.Outport]), block);
            end
            found = strings(0, 1);
            for block = testCase.blocks()
                names = string(get_param(block, "Name"));
                type = string(get_param(block, "BlockType"));
                if ismember(type, ["Inport", "Outport"]) && string(get_param(block, "IsBusElementPort")) == "on"
                    port = string(get_param(block, "PortName"));
                    if block == both, port = "vehicle_land_detected"; end   % the page has this signal as an input and as an output
                    names = [names, port, split(string(get_param(block, "Element")), ".")']; %#ok<AGROW>
                elseif ismember(type, ["Goto", "From"])
                    names(end + 1) = string(get_param(block, "GotoTag")); %#ok<AGROW>
                elseif type == "SubSystem" && string(get_param(block, "Mask")) == "on"
                    names = [names, string(regexp(get_param(block, "MaskDisplay"), "'[^']*'", "match"))]; %#ok<AGROW>
                end
                for port = reshape(get_param(block, "PortHandles").Outport, 1, []), names(end + 1) = string(get_param(port, "Name")); end %#ok<AGROW>
                bad = names(contains(names, suffix));
                found = [found; block + ": " + bad(:)]; %#ok<AGROW>
            end
            testCase.verifyEmpty(found, strjoin(found, newline));
        end

        function everyDelayedFunctionInputShowsThePlainName(testCase)
            % The input of the code is called ..._prev; the mask of the block shows the name of the line. Simulink would draw its own
            % label below, so the mask hides those and draws the label of every port of the block.
            checked = 0;
            for block = modelEquivalenceTest.functions(testCase.Model)'
                path = testCase.Model + "/" + block;
                chart = sfroot().find("-isa", "Stateflow.EMChart", "Path", char(path));
                inputs = reshape(chart.find("-isa", "Stateflow.Data", "Scope", "Input"), 1, []);
                delayed = endsWith(string({inputs.Name}), "_prev");
                if ~any(delayed), continue, end
                testCase.verifyEqual(string({get_param(path, "Mask"), get_param(path, "MaskIconOpaque")}), ["on", "opaque"], block);
                shown = string(get_param(path, "MaskDisplay"));
                outputs = reshape(chart.find("-isa", "Stateflow.Data", "Scope", "Output"), 1, []);
                want = [compose("port_label('input', %d, '%s')", [inputs.Port]', regexprep(string({inputs.Name})', "_prev$", "")); ...
                    compose("port_label('output', %d, '%s')", [outputs.Port]', string({outputs.Name})')];
                testCase.verifyEqual(sort(string(regexp(shown, "port_label\([^)]*\)", "match"))'), sort(want), block);
                checked = checked + nnz(delayed);
            end
            testCase.verifyEqual(checked, 21);
        end

        function signalObjectsAreComplete(testCase)
            % No unit only for flags and for the state vectors, which list their units in the description.
            unitless = ["x_k", "x_next", "propeller_level_valid", "propeller_model_valid", "in_contact", "rate_landed", "torque_setpoint_achieved", ...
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
                        key = string(get_param(port, "DataLoggingName"));
                        if key ~= name, testCase.verifyEqual(string(get_param(port, "DataLoggingNameMode")), "Custom", block); end
                        if endsWith(block, "/vehicle/physics/rt_actuator_outputs")   % the log keeps its key (ADR-0007), the line shows the plain name
                            testCase.verifyEqual([name, key], ["actuator_outputs", "actuator_outputs_prev_g0"], block);
                            name = key;
                        end
                        testCase.verifyEqual(key, name, block);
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
