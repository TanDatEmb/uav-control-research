classdef modelScheduleTest < matlab.unittest.TestCase
    % models/uav_first_flight.slx holds every row of models.firstFlightSchedule, read from the file without a rebuild
    % (issue #199): place, rate, code, types, start values and wiring. Positions, sizes and annotations are free.
    % The Rate Transitions, the settings and the logged signals are in tests/modelEquivalenceTest.m, the Variant
    % Subsystems in tests/modelVariantTest.m. Needs the project open (model_data.sldd). Nothing is compiled or saved.

    properties (Constant)
        Model = "uav_first_flight"
        % The rotor speed delay of the table stands in front of each input that reads it (#281): the block of the table, and its repeats.
        Delay = "vehicle/physics/rotor_group/rotor_speed_delay"
        Repeats = "vehicle/physics/rotor_group/rotor_speed_delay_motor_electrical"
    end

    properties (TestParameter)
        % One deliberate break each: what is changed in the loaded model, and the start of the line that reports it.
        fault = struct( ...
            "removedBlock", {{@(m) delete_block(m + models.pagePath("/vehicle/g0/wrench_sum")), "missing: vehicle/g0/wrench_sum"}}, ...
            "extraFunction", {{@(m) add_block(m + models.pagePath("/vehicle/g0/wrench_sum"), m + models.pagePath("/vehicle/g0/second_sum")), ...
                "not in the schedule: vehicle/g0/second_sum"}}, ...
            "movedToOtherGroup", {{@modelScheduleTest.moveBlock, "missing: flight_stack/g1/output_stage"}}, ...
            "wrongCall", {{@(m) modelScheduleTest.edit(m, models.pagePath("vehicle/g0/rigid_body"), "p.dt0", "2 * p.dt0"), ...
                "code: vehicle/g0/rigid_body"}}, ...
            "wrongCallInOneLevel", {{@(m) modelScheduleTest.edit(m, ...
                models.pagePath("vehicle/g0/rotor_group/propeller_aero/gzFull/propeller_aero_step"), "p.rotor", "p.vehicle"), ...
                "code: vehicle/g0/rotor_group/propeller_aero/gzFull/propeller_aero_step"}}, ...
            "wrongRate", {{@(m) modelScheduleTest.setRate(m, models.pagePath("flight_stack/g2/mc_att_control"), "p.dt1"), ...
                "rate: flight_stack/g2/mc_att_control"}}, ...
            "wrongDelayRate", {{@(m) set_param(m + models.pagePath("/flight_stack/g1/cmd_delay"), "SampleTime", "p.dt2"), ...
                "rate: flight_stack/g1/cmd_delay"}}, ...
            "wrongStart", {{@(m) set_param(m + models.pagePath("/vehicle/g0/force_delay"), "InitialCondition", "ic.torque"), ...
                "start value: vehicle/g0/force_delay"}}, ...
            "wrongStartOfARepeatedDelay", {{@(m) set_param(m + "/" + modelScheduleTest.Repeats(1), "InitialCondition", "0"), ...
                "repeated delay: vehicle/g0/rotor_group/rotor_speed_delay_motor_electrical"}}, ...
            "swappedInputs", {{@modelScheduleTest.swapInputs, "readers of rotor_thrust_n"}})
    end

    methods (TestClassSetup)
        function setUp(testCase)
            root = string(fileparts(fileparts(mfilename("fullpath"))));
            for folder = ["src", "tools", "tests", "config", "config/vehicle", "config/alloc", "config/ctrl", ...
                    "config/estimator", "config/profiles", "config/env", "config/power"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (TestMethodSetup)
        function loadModel(testCase)
            modelEquivalenceTest.close();
            testCase.addTeardown(@() modelEquivalenceTest.close());
            root = fileparts(fileparts(mfilename("fullpath")));
            load_system(fullfile(root, "models", testCase.Model + ".slx"));
        end
    end

    methods (Static)
        function found = differences(model, rows)
            % What the loaded model has different from the rows, one line of text each; empty when they agree.
            found = strings(0, 1);
            rows = rows([rows.inModel]);
            for k = 1:numel(rows)   % the page and the name of each block: a rate group can have several pages
                parts = split(models.pagePath(rows(k).scope + "/" + rows(k).block), "/");
                rows(k).scope = strjoin(parts(1:end - 1), "/");
                rows(k).block = parts(end);
            end
            expected = strings(0, 1);
            for row = rows
                expected = [expected; modelScheduleTest.paths(row)]; %#ok<AGROW>
            end
            actual = modelEquivalenceTest.functions(model);
            for type = ["UnitDelay", "DigitalClock", "Constant"]
                blocks = string(find_system(model, "MatchFilter", @Simulink.match.allVariants, "BlockType", type));
                blocks = extractAfter(blocks(:), model + "/");
                inside = arrayfun(@(b) any(startsWith(b, actual + "/")), blocks);   % of a MATLAB Function block
                actual = [actual; blocks(~inside)]; %#ok<AGROW>
            end
            repeats = modelScheduleTest.Repeats;
            expected = [expected; repeats];
            missing = setdiff(expected, actual);
            extra = setdiff(actual, [expected; "monitor/signals/" + ["flight_readout"; "chart_readout"]]);   % the display only observes
            found = [found; "missing: " + missing(:); "not in the schedule: " + extra(:)];
            if ~isempty(found), return, end   % the lines around a missing block have no reader to name

            for name = ["InitialCondition", "SampleTime"]
                for repeat = repeats'
                    want = string(get_param(model + "/" + modelScheduleTest.Delay, name));
                    found = [found; modelScheduleTest.compare(model + "/" + repeat, name, want, "repeated delay")]; %#ok<AGROW>
                end
            end
            for row = rows
                rate = "p.dt" + regexp(models.pagePath(row.scope + "/" + row.block, "table"), "(?<=/g)\d", "match", "once");
                path = model + "/" + row.scope + "/" + row.block;
                switch row.kind
                    case "function"
                        for block = modelScheduleTest.paths(row)'
                            found = [found; modelScheduleTest.functionDifferences(model, block, row, rate)]; %#ok<AGROW>
                        end
                    case "delay"
                        found = [found; modelScheduleTest.compare(path, "InitialCondition", row.call, "start value"); ...
                            modelScheduleTest.compare(path, "SampleTime", rate, "rate")]; %#ok<AGROW>
                    case "clock"
                        found = [found; modelScheduleTest.compare(path, "SampleTime", rate, "rate")]; %#ok<AGROW>
                    case "constant"
                        found = [found; modelScheduleTest.compare(path, "Value", row.call, "value"); ...
                            modelScheduleTest.compare(path, "OutDataTypeStr", row.outputs(1, 2), "type"); ...
                            modelScheduleTest.compare(path, "SampleTime", "inf", "rate")]; %#ok<AGROW>
                end
                % Wiring: the blocks that read each output, with their input port numbers.
                ports = get_param(path, "PortHandles").Outport;
                if numel(ports) ~= size(row.outputs, 1)
                    found(end + 1, 1) = "outputs: " + row.scope + "/" + row.block; %#ok<AGROW>
                    continue
                end
                for q = 1:numel(ports)
                    signal = row.outputs(q, 1);
                    want = strings(1, 0);
                    for reader = rows
                        at = find(extractBefore(reader.inputs + ":", ":") == signal);
                        want = [want, reader.scope + "/" + reader.block + "/" + at]; %#ok<AGROW>
                    end
                    have = modelEquivalenceTest.readers(model, ports(q));
                    if any(want == modelScheduleTest.Delay + "/1"), want = [want, repeats' + "/1"]; end %#ok<AGROW>
                    if row.scope + "/" + row.block == modelScheduleTest.Delay
                        for repeat = repeats'
                            more = modelEquivalenceTest.readers(model, get_param(model + "/" + repeat, "PortHandles").Outport);
                            if isempty(more), found(end + 1, 1) = "repeated delay: " + repeat + " has no reader"; end %#ok<AGROW>
                            have = [have(:); more(:)];
                        end
                    end
                    if ~isequal(sort(have(:)), sort(want(:)))
                        found(end + 1, 1) = "readers of " + signal + ": " + strjoin(sort(have), " ") + " instead of " ...
                            + strjoin(sort(want), " "); %#ok<AGROW>
                    end
                end
            end
        end

        function found = compare(path, parameter, want, what)
            have = string(get_param(path, parameter));
            found = strings(0, 1);
            if have ~= want
                found = what + ": " + extractAfter(path, "/") + " has " + have + " instead of " + want;
            end
        end

        function blocks = paths(row)
            % The blocks of a row: one, or one in each choice of the Variant Subsystem of a swappable part.
            blocks = row.scope + "/" + row.block;
            if row.level ~= ""
                blocks = blocks + "/" + modelScheduleTest.members(row) + "/" + row.block + "_step";
            end
        end

        function names = members(row)
            part = regexp(row.level, "\w+$", "match", "once");
            names = string(enumeration(variant_sets().x500_L0.(part)));
        end

        function found = functionDifferences(model, block, row, rate)
            found = strings(0, 1);
            chart = sfroot().find("-isa", "Stateflow.EMChart", "Path", char(model + "/" + block));
            if ~isequal(modelScheduleTest.lines(chart.Script), modelScheduleTest.lines(modelScheduleTest.code(block, row)))
                found(end + 1, 1) = "code: " + block;
            end
            if string(chart.ChartUpdate) ~= "DISCRETE" || string(chart.SampleTime) ~= rate
                found(end + 1, 1) = "rate: " + block + " has " + string(chart.SampleTime) + " instead of " + rate;
            end
            inputs = row.inputs(contains(row.inputs, ":"));
            typed = [row.outputs; extractBefore(inputs(:), ":"), extractAfter(inputs(:), ":")];   % "" = inherited, not compared
            code = modelScheduleTest.code(block, row);
            for name = intersect(split(extractBetween(code(1), "f(", ")"), ", ")', ["p", "p_mode", "ic", "k"])
                data = chart.find("-isa", "Stateflow.Data", "Name", char(name));
                if isempty(data) || string(data.Scope) ~= "Parameter", found(end + 1, 1) = "scope: " + block + " " + name; end %#ok<AGROW>
            end
            for k = find(typed(:, 2) ~= "")'
                data = chart.find("-isa", "Stateflow.Data", "Name", char(typed(k, 1)));
                if isempty(data) || string(data.DataType) ~= typed(k, 2)
                    found(end + 1, 1) = "type: " + block + " " + typed(k, 1); %#ok<AGROW>
                end
            end
        end

        function text = code(block, row)
            % The code that the row stands for (see the help of models.firstFlightSchedule).
            outputs = strjoin(row.outputs(:, 1), ", ");
            left = outputs;
            if size(row.outputs, 1) > 1, left = "[" + outputs + "]"; end
            parameters = "p";   % Simulink writes the parameters of the block behind its inputs
            if (row.state ~= "" && ~contains(row.state, "(")) || contains(row.call + row.fallback, "ic."), parameters(end + 1) = "ic"; end
            if ~isempty(regexp(row.call + " " + row.fallback + " " + row.state, "(?<![\w.])k(?!\w)", "once")), parameters(end + 1) = "k"; end
            text = "function " + left + " = f(" + strjoin([extractBefore(row.inputs + ":", ":"), parameters], ", ") + ")";
            call = left + " = " + row.call + ";";
            if row.state ~= ""
                text = [text; "persistent s"];
                first = "ic." + row.state;
                if contains(row.state, "("), first = row.state; end   % the same start for every flight
                call = ["if isempty(s)"; "s = " + first + ";"; "end"; "[" + outputs + ", s] = " + row.call + ";"];
            end
            if row.level ~= ""   % the choice runs its own level, whatever p holds (ADR-0006 D77 rule 5)
                owner = extractBefore(row.level, ".");
                part = regexp(row.level, "\w+$", "match", "once");
                member = regexp(block, "[^/]+(?=/[^/]+$)", "match", "once");
                text = [text; "p_" + owner + " = p." + owner + ";"; ...
                    "p_" + row.level + " = " + class(variant_sets().x500_L0.(part)) + "." + member + ";"];
                call = regexprep(call, "(?<![\w.])p\." + owner + "(?!\w)", "p_" + owner);
            end
            if row.condition ~= ""
                call = ["if p." + row.condition; call; "else"; left + " = " + row.fallback + ";"; "end"];
            end
            text = [text; call; "end"];
            if any(row.block == ["mc_pos_control", "flight_sequencer"])   % a switch decides which fields of k they read (ADR-0006 D52)
                text = regexprep(text, "(?<![\w.])p(?=[.,)])", "p_mode");
            end
        end

        function text = lines(script)
            % Code lines without comments, blanks and the name of the function.
            text = splitlines(strjoin(string(script), newline));
            text = regexprep(text, ["%.*$", "\s+"], "");
            text(1) = regexprep(text(1), "=\w+\(", "=f(");
            text = text(text ~= "");
        end

        function edit(model, block, old, new)
            chart = sfroot().find("-isa", "Stateflow.EMChart", "Path", char(model + "/" + block));
            script = string(chart.Script);
            assert(contains(script, old), "modelScheduleTest:edit", "%s is not in the code of %s", old, block);
            chart.Script = char(replace(script, old, new));
        end

        function setRate(model, block, rate)
            chart = sfroot().find("-isa", "Stateflow.EMChart", "Path", char(model + "/" + block));
            chart.SampleTime = char(rate);
        end

        function moveBlock(model)
            add_block(model + models.pagePath("/flight_stack/g1/output_stage"), model + models.pagePath("/flight_stack/g2/output_stage"));
            delete_block(model + models.pagePath("/flight_stack/g1/output_stage"));
        end

        function swapInputs(model)
            group = model + models.pagePath("/vehicle/g0/rotor_group");
            ports = get_param(group + "/hub_wrench", "PortHandles").Inport(1:2);
            sources = arrayfun(@(h) get_param(get_param(h, "Line"), "SrcPortHandle"), ports);
            for k = 1:2, delete_line(group, sources(k), ports(k)); end
            for k = 1:2, add_line(group, sources(3 - k), ports(k)); end
        end
    end

    methods (Test)
        function everyRowIsInTheFile(testCase)
            testCase.verifyEqual(modelScheduleTest.differences(testCase.Model, models.firstFlightSchedule()), strings(0, 1));
        end

        function aNewRowIsReported(testCase)
            % A merge that brings a row the file does not have yet.
            rows = models.firstFlightSchedule();
            rows(end + 1) = rows([rows.block] == "wrench_sum");
            rows(end).block = "new_step";
            rows(end).outputs(:, 1) = ["new_force"; "new_torque"];
            testCase.verifyEqual(modelScheduleTest.differences(testCase.Model, rows), models.pagePath("missing: vehicle/g0/new_step"));
        end

        function aFaultIsReported(testCase, fault)
            fault{1}(testCase.Model);
            found = modelScheduleTest.differences(testCase.Model, models.firstFlightSchedule());
            testCase.verifyTrue(any(startsWith(found, models.pagePath(fault{2}))), strjoin(["found:"; found], newline));
        end

        function theScriptCannotReplaceTheFile(testCase)
            % A copy of the script in a temporary repo root: a broken guard must not reach the real file.
            id = "build_first_flight_model:frozen";
            root = string(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder);
            for folder = ["tools", "models/images", "other"], mkdir(fullfile(root, folder)); end
            copyfile(which("build_first_flight_model"), fullfile(root, "tools"));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "tools")));
            testCase.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(root));
            testCase.assertTrue(startsWith(which("build_first_flight_model"), root));
            testCase.verifyError(@() build_first_flight_model(), id);
            testCase.verifyError(@() build_first_flight_model(string(missing)), id);
            for name = [fullfile(root, "models"), fullfile(root, "models", "..", "models") + filesep, "models", "models/images", "", " ", "no_such_folder"]
                testCase.verifyError(@() build_first_flight_model(name), id, "models/ is empty, folder '" + name + "'");
            end
            file = fullfile(root, "other", "uav_first_flight.slx");
            writelines("the source", file);
            testCase.verifyError(@() build_first_flight_model("other"), id, "a folder that holds the file");
            testCase.verifyEqual(strtrim(string(fileread(file))), "the source");
            testCase.verifyEmpty(dir(fullfile(root, "models", "**", "*.slx")));
        end

        function layoutIsFree(testCase)
            block = testCase.Model + models.pagePath("/vehicle/g0/wrench_sum");
            set_param(block, "Position", get_param(block, "Position") + [40 60 140 120]);
            add_block("built-in/Note", testCase.Model + "/a description");
            testCase.verifyEqual(modelScheduleTest.differences(testCase.Model, models.firstFlightSchedule()), strings(0, 1));
        end
    end
end
