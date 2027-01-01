classdef modelCanvasTest < matlab.unittest.TestCase
    % What the canvas of the model shows comes from the parameters (ADR-0006 D78 rule 9): no typed value, templates and scales
    % that follow the model workspace, and buttons whose action exists. Needs the project open. Nothing is saved.

    properties (Constant)
        Model = "uav_first_flight"
        Unit = "\d\s*(ms|m|s|kg|V|A|N|Hz|k?rpm|deg|degC|mAh|rad/s|%)(?![A-Za-z])"
    end

    properties (TestParameter)
        fault = struct( ...
            "typedInText", {{@(m) Simulink.Annotation(char(m + "/vehicle"), 'Mass 2.06 kg'), "Mass 2.06 kg"}}, ...
            "typedInHeading", {{@(m) Simulink.Annotation(char(m), 'Position loop, every 20 ms'), "every 20 ms"}}, ...
            "typedOnBlock", {{@(m) set_param(m + "/vehicle", "MaskDisplay", "text(0.5, 0.5, '14.8 V')" + newline + "% look"), "/vehicle"}}, ...
            "typedInTemplate", {{@(m) modelCanvasTest.template(m, "Mass {mass} kg, 14.8 V"), "typed in a template: Mass {mass} kg, 14.8 V"}}, ...
            "typedOnOtherMask", {{@(m) set_param(m + "/vehicle", "MaskDisplay", "text(0.5, 0.5, ""12 mAh"")"), "/vehicle"}}, ...
            "unknownName", {{@(m) modelCanvasTest.template(m, "Mass {weight} kg"), "not filled: Mass {weight} kg"}}, ...
            "nameWithUnit", {{@(m) Simulink.Annotation(char(m + "/monitor"), 'Roll, deg'), "name and unit in one text: Roll, deg"}})
    end

    methods (TestClassSetup)
        function setUp(testCase)
            root = string(fileparts(fileparts(mfilename("fullpath"))));
            for folder = ["src", "tools", "tests", "config", "config/vehicle", "config/alloc", "config/ctrl", ...
                    "config/estimator", "config/profiles", "config/env", "config/power", "models/images"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
        end
    end

    methods (TestMethodSetup)
        function loadModel(testCase)
            if bdIsLoaded(testCase.Model), close_system(testCase.Model, 0); end
            testCase.addTeardown(@() modelCanvasTest.unload());
            root = fileparts(fileparts(mfilename("fullpath")));
            load_system(fullfile(root, "models", testCase.Model + ".slx"));
        end
    end

    methods (Static)
        function unload()
            if bdIsLoaded(modelCanvasTest.Model), close_system(modelCanvasTest.Model, 0); end
        end

        function unloadClasses()
            % The classes of an earlier test stay loaded in the session and make which answer "Not on MATLAB path" for a
            % folder that is off the path; the tests that look for them off the path clear them first (issue #389).
            clear classes
        end

        function forget(names)
            for name = names, if isappdata(0, name), rmappdata(0, name); end, end
        end

        function [t, y] = samples(values)
            % Time and the data of each element, one row per sample; also of the elements of buses in a bus (esc of EscStatus).
            parts = {values};
            while any(cellfun(@isstruct, parts))
                parts = cellfun(@modelCanvasTest.elements, parts, "UniformOutput", false);
                parts = vertcat(parts{:});
            end
            t = parts{1}.Time; y = cell(size(parts));
            for i = 1:numel(parts)
                d = parts{i}.Data;
                if ~parts{i}.IsTimeFirst, d = permute(d, [ndims(d), 1:ndims(d) - 1]); end
                y{i} = reshape(d, numel(t), []);
            end
        end

        function parts = elements(value)
            if isstruct(value), parts = reshape(struct2cell(value), [], 1); else, parts = {value}; end
        end

        function list = annotations(m)
            list = reshape(find_system(m, "FindAll", "on", "LookUnderMasks", "all", "MatchFilter", ...
                @Simulink.match.allVariants, "Type", "annotation"), 1, []);
        end

        function speed = shownMaximum(m, out)
            % Greatest motor speed (rpm) in the analysis window of a result: the label of its limit line.
            assignin("base", "out", out);
            previous = warning("error", "flown_parameters:unknown");
            restore = onCleanup(@() warning(previous));
            canvas_action("analyze", m);
            fig = findall(groot, "Type", "figure", "Name", "Flight analysis");
            label = string(get(findall(fig, "Type", "ConstantLine"), "Label"));
            speed = double(extractAfter(label(startsWith(label, "maximum ")), "maximum "));
            delete(fig);
        end

        function text = plain(h)
            text = regexprep(string(get_param(h, "Text")), "<style.*?</style>|<[^>]*>", "");
        end

        function template(m, text)
            a = Simulink.Annotation(char(m), char(text));
            a.Tag = char(text);
        end

        function bad = typedValues(m)
            % Texts, block pictures and picture files with a number and a unit, templates that stayed empty, units after a comma.
            bad = strings(0, 1);
            for h = modelCanvasTest.annotations(m)
                text = modelCanvasTest.plain(h);
                if ~contains(string(get_param(h, "Tag")), "{") && ~isempty(regexp(text, modelCanvasTest.Unit, "once")), bad(end + 1, 1) = text; end %#ok<AGROW>
                rest = regexprep(regexprep(string(get_param(h, "Tag")), "<style.*?</style>|<[^>]*>", ""), "\{\w+\}", "");
                if ~isempty(regexp(rest, modelCanvasTest.Unit, "once"))
                    bad(end + 1, 1) = "typed in a template: " + string(get_param(h, "Tag")); %#ok<AGROW>
                end
                if ~isempty(regexp(text, "\{\w+\}", "once")), bad(end + 1, 1) = "not filled: " + text; end %#ok<AGROW>
                if ~isempty(regexp(text, "^\s*[^,.]+, (m|m/s|deg|deg/s|rpm|V|A|N|%|s)\s*$", "once"))
                    bad(end + 1, 1) = "name and unit in one text: " + text; %#ok<AGROW>
                end
            end
            for b = reshape(string(find_system(m, "LookUnderMasks", "all", "MatchFilter", @Simulink.match.allVariants, "Mask", "on")), 1, [])
                text = string(get_param(b, "MaskDisplay"));
                typed = [reshape(extractBetween(text, "'", "'"), 1, []), reshape(extractBetween(text, """", """"), 1, [])];
                if ~isempty(regexp(join(["", typed]), modelCanvasTest.Unit, "once")), bad(end + 1, 1) = b; end %#ok<AGROW>
            end
            for f = dir(fullfile(fileparts(which("rigid_body.svg")), "*.svg"))'
                text = join(["", extractBetween(string(fileread(fullfile(f.folder, f.name))), "<text", "</text>")']);
                if ~isempty(regexp(regexprep(text, "[^>]*>", " "), modelCanvasTest.Unit, "once")), bad(end + 1, 1) = f.name; end %#ok<AGROW>
            end
        end
    end

    methods (Test)
        function noValueIsTyped(testCase)
            testCase.verifyEqual(modelCanvasTest.typedValues(testCase.Model), strings(0, 1));
        end

        function aTypedValueIsFound(testCase, fault)
            fault{1}(testCase.Model);
            testCase.verifySubstring(strjoin(modelCanvasTest.typedValues(testCase.Model), newline), fault{2});
        end

        function textsAndScalesFollowTheParameters(testCase)
            m = testCase.Model;
            w = get_param(m, "ModelWorkspace"); p = model_p(m); k = w.getVariable("k");
            p.mass_properties.mass_kg = 3.5; p.dt0 = 0.0005; p.propulsion.SIM_GZ_EC_MAX = 800;
            p.battery_params.level.battery = power.BatteryModel.rint; p.battery_params.cells_in_series = 6;
            k.Value.flight_sequence.offset_m(3, :) = -6;
            w.assignin("p", models.tunable(p)); w.assignin("k", k);
            set_param(m, "Dirty", "off");
            canvas_values(m);
            testCase.verifyEqual(string(get_param(m, "Dirty")), "off", "the model is not marked as changed");
            text = strjoin(arrayfun(@(h) modelCanvasTest.plain(h), modelCanvasTest.annotations(m)), newline);
            for expected = ["3.50 kg", "every 0.5 ms", "6 cells in series"]
                testCase.verifySubstring(text, expected);
            end
            testCase.verifyEmpty(regexp(text, "2\.06 kg|every 0\.25 ms|constant source", "once"));
            top = 800 * max([p.rotor.omega_max_scale]) * 30 / pi;   % rad/s to rpm by hand
            for motor = m + "/monitor/motor_" + (1:4)
                limits = get_param(motor, "Limits");
                testCase.verifyGreaterThan(limits(end), top);
                testCase.verifyLessThan(limits(end), 1.03 * top + 1000);
            end
            full = 6 * max(p.battery_params.ocv_cell_v);
            limits = get_param(m + "/monitor/voltage", "Limits");
            testCase.verifyLessThan(limits(1), full);
            testCase.verifyGreaterThan(limits(end), full);
            limits = get_param(m + "/monitor/height", "Limits");
            testCase.verifyGreaterThan(limits(end), 6);
        end

        function everyCaseHasItsScales(testCase)
            % The InitFcn runs for every flight, also for one that starts in the air and has no flight sequence.
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "config", "scenario")));
            workspace = get_param(testCase.Model, "ModelWorkspace");
            cases = first_flight_cases();
            for c = cases
                [p, ~, cfg, k] = models.firstFlightSetup(case_config(c));
                assignin(workspace, "p", models.tunable(p));
                assignin(workspace, "p_mode", models.pMode(p));
                assignin(workspace, "k", models.tunable(k));
                canvas_values(testCase.Model);
                testCase.verifyEqual(double(string(get_param(testCase.Model + "/flight_analysis/chart_up_m", "TimeSpan"))), cfg.duration_s, ...
                    "AbsTol", 1e-9, c.name);
                limits = get_param(testCase.Model + "/monitor/height", "Limits");
                target = -c.position_ned_m(3);
                if ~isempty(c.sequence), target = -min(c.sequence.offset_m(3, :)); end
                testCase.verifyGreaterThan(limits(end), target, c.name);
            end
        end

        function theSliderShowsTheHeight(testCase)
            % down_offset_m counts down; the labels on its face are the heights between its limits, low on the left.
            b = testCase.Model + "/monitor/down_offset_m";
            canvas_values(testCase.Model);
            c = string(get_param(b, "Configuration"));
            testCase.verifySubstring(c, """scaleDirection"":""RL""");
            testCase.verifySubstring(c, """ScaleDirection"":""Counterclockwise""", "without it the handle keeps the other direction");
            code = replace(string(regexp(c, '(?<="BackgroundImageComponent".*?base64,)[^"]*', "match", "once")), "\/", "/");
            face = string(char(matlab.net.base64decode(code)));
            labels = double(string(regexp(face, "(?<=>)-?\d+(?=</text>)", "match")));
            at = double(string(regexp(face, '(?<=<text x=")[\d.]+', "match")));
            testCase.verifyEqual(labels, 1:5, "limits -5 to -1 down");
            testCase.verifyTrue(issorted(at, "strictascend"));
        end

        function buttonsWorkWithTheProjectPathOnly(testCase)
            % A fresh session has no config subfolder on the path.
            saved = path;
            testCase.addTeardown(@() path(saved));
            root = string(fileparts(fileparts(mfilename("fullpath"))));
            entries = string(split(path, pathsep));
            path(strjoin(entries(~startsWith(entries, fullfile(root, "config") + filesep)), pathsep));
            canvas_action("view", testCase.Model);
            testCase.addTeardown(@() delete(findall(groot, "Type", "figure", "Name", "Flight view")));
            testCase.verifyNumElements(findall(groot, "Type", "figure", "Name", "Flight view"), 1);
            testCase.verifyEqual(string(get_param(testCase.Model, "StartFcn")), "canvas_action('listen', '" + testCase.Model + "')");
            evalin("base", "clear out");
            testCase.verifyError(@() canvas_action("analyze", testCase.Model), "canvas_action:noFlight");
            testCase.verifyError(@() canvas_action("replay", testCase.Model), "canvas_action:noFlight");
        end

        function theLiveViewFollowsOneRun(testCase)
            % The listener reads the view output of flight_readout, and the settings of the live run end with the run.
            canvas_action("view", testCase.Model);
            testCase.addTeardown(@() canvas_action("done", testCase.Model));
            fig = findall(groot, "Type", "figure", "Name", "Flight view");
            testCase.addTeardown(@() delete(findall(groot, "Type", "figure", "Name", "Flight view")));
            set_param(testCase.Model, "EnablePacing", "on", "PacingRate", 1, "Dirty", "off");
            stop = get_param(testCase.Model, "StopTime");
            testCase.addTeardown(@() set_param(testCase.Model, "StopTime", stop, "Dirty", "off"));
            set_param(testCase.Model, "StopTime", "0.5", "Dirty", "off");
            sim(testCase.Model, "ReturnWorkspaceOutputs", "on");
            title = findall(fig, "Type", "textboxshape");
            testCase.verifyTrue(any(arrayfun(@(a) contains(strjoin(string(a.String)), "t = 0.5 s"), title)), "the last sample is drawn");
            for name = ["StartFcn", "StopFcn"]
                testCase.verifyEqual(string(get_param(testCase.Model, name)), "", name);
            end
            testCase.verifyEqual(string(get_param(testCase.Model, "EnablePacing")), "off");
            testCase.verifyEqual(string(get_param(testCase.Model, "Dirty")), "off");
        end

        function everyReadoutInputGetsItsSignal(testCase)
            % The input of a readout has the name of the bus element that feeds it, through one Rate Transition and, when both readouts read it, a tag. Only the code calls a delayed one ..._prev (#281).
            scope = testCase.Model + "/monitor/signals";
            for block = scope + ["/flight_readout", "/chart_readout"]
                chart = sfroot().find("-isa", "Stateflow.EMChart", "Path", char(block));
                inputs = chart.find("-isa", "Stateflow.Data", "Scope", "Input");
                [~, order] = sort([inputs.Port]);
                inputs = string({inputs(order).Name});
                ports = get_param(block, "PortHandles").Inport;
                testCase.assertEqual(numel(inputs), numel(ports));
                for k = 1:numel(ports)
                    from = get_param(get_param(ports(k), "Line"), "SrcBlockHandle");
                    if string(get_param(from, "BlockType")) == "From"   % read by both readouts: the tag starts at the Rate Transition
                        goto = find_system(scope, "SearchDepth", 1, "BlockType", "Goto", "GotoTag", get_param(from, "GotoTag"));
                        testCase.assertNumElements(goto, 1);
                        from = get_param(get_param(get_param(goto{1}, "PortHandles").Inport, "Line"), "SrcBlockHandle");
                    end
                    testCase.assertEqual(string(get_param(from, "BlockType")), "RateTransition");
                    from = get_param(get_param(get_param(from, "PortHandles").Inport, "Line"), "SrcBlockHandle");
                    testCase.verifyEqual(string(get_param(from, "Element")), erase(inputs(k), "_prev" + textBoundary("end")), block);
                end
            end
        end

        function aMotorChartShowsSpeedAndCommand(testCase)
            block = testCase.Model + "/monitor/signals/chart_readout";
            chart = sfroot().find("-isa", "Stateflow.EMChart", "Path", char(block));
            outputs = chart.find("-isa", "Stateflow.Data", "Scope", "Output");
            [~, order] = sort([outputs.Port]);
            outputs = string({outputs(order).Name});
            for k = 1:4
                binding = get_param(testCase.Model + "/flight_analysis/chart_motor_" + k + "_krpm", "Binding");
                at = cellfun(@(s) double(s.OutputPortIndex), binding);
                source = string(cellfun(@(s) char(s.BlockPath.getBlock(1)), binding, "UniformOutput", false));
                testCase.verifyTrue(all(source == block), "motor " + k);
                testCase.verifyEqual(outputs(at), "motor_" + k + ["_krpm", "_sp_krpm"]);
            end
        end

        function aLiveFlightDoesNotStopAfterItsStart(testCase)
            % #316: the first Dashboard tick holds the simulation for about 1.4 s. In a live flight that happens at t = 0.
            canvas_action("view", testCase.Model);
            testCase.addTeardown(@() canvas_action("done", testCase.Model));
            testCase.addTeardown(@() delete(findall(groot, "Type", "figure", "Name", "Flight view")));
            wall = containers.Map("KeyType", "double", "ValueType", "double"); clock = tic;
            set_param(testCase.Model, "StartFcn", get_param(testCase.Model, "StartFcn") + "; setappdata(0, 'clock_316', add_exec_event_listener('" + ...
                testCase.Model + "/monitor/signals/flight_readout', 'PostOutputs', getappdata(0, 'note_316')))");
            setappdata(0, "note_316", @(block, ~) note(block.CurrentTime));
            testCase.addTeardown(@() modelCanvasTest.forget(["note_316", "clock_316"]));
            set_param(testCase.Model, "EnablePacing", "on", "PacingRate", 1, "Dirty", "off");
            out = sim(testCase.Model, "StopTime", "1.5", "ReturnWorkspaceOutputs", "on");
            t = cell2mat(keys(wall)); at = cell2mat(values(wall));
            testCase.assertNumElements(t, 38, "25 Hz");
            testCase.verifyLessThan(max(diff(at(t > 0))), 0.5, "s of wall time between two samples in flight");
            testCase.verifyGreaterThan(at(end) - at(2), 1.2, "s of wall time for the last 1.44 s: still paced, no fast forward");
            testCase.verifyNumElements(out.logsout.get("x_k").Values.Time, 6001, "every sample is logged");

            function note(time), wall(time) = toc(clock); end
        end

        function anEndlessFlightLogsItsLastPart(testCase)
            % #316: the same values as the end of the full log, and the analysis and the replay read them.
            m = testCase.Model;
            testCase.addTeardown(@() evalin("base", "clear out"));
            full = sim(m, "StopTime", "6", "ReturnWorkspaceOutputs", "on").logsout;
            log_window(m, 2);
            out = sim(m, "StopTime", "6", "ReturnWorkspaceOutputs", "on");
            testCase.assertEqual(out.logsout.numElements, full.numElements);
            for k = 1:full.numElements
                name = full.getElement(k).Name;
                [t, y] = modelCanvasTest.samples(full.getElement(k).Values);
                [tPart, yPart] = modelCanvasTest.samples(out.logsout.get(name).Values);
                [found, at] = ismember(round(tPart / 0.00025), round(t / 0.00025));
                testCase.assertTrue(all(found), name);
                testCase.verifyEqual(yPart, cellfun(@(d) d(at, :), y, "UniformOutput", false), name);
                if name == "mass_properties", continue, end
                testCase.verifyGreaterThan(tPart(end), 6 - 0.0401, name);
                if name == "in_contact"
                    testCase.verifyEqual([tPart(1), median(diff(tPart))], [0 0.04], "AbsTol", 1e-9, name);
                else
                    testCase.verifyEqual(tPart(end) - tPart(1), 2, "AbsTol", 1e-9, name);
                    testCase.verifyEqual(median(diff(tPart)), max(0.002, median(diff(t))), "AbsTol", 1e-9, name);
                end
            end
            assignin("base", "out", out);
            canvas_action("analyze", m);
            fig = findall(groot, "Type", "figure", "Name", "Flight analysis"); testCase.addTeardown(@() delete(fig));
            testCase.verifyTrue(any(arrayfun(@(a) isequal(round(a.XLim, 6), [4 6]), findall(fig, "Type", "axes"))), "the time axis is that of the log");
            canvas_action("replay", m);
            testCase.addTeardown(@() delete(findall(groot, "Type", "figure", "Tag", "replay3d")));
            view = findall(groot, "Type", "figure", "Tag", "replay3d");
            testCase.assertNumElements(view, 1);
            pause(0.3);
            shown = regexp(strjoin(string(get(findall(view, "Type", "text"), "String"))), "t = (\S+) s", "tokens", "once");
            testCase.verifyEqual(str2double(shown(1)), 5, "AbsTol", 1, "the replay runs from 4 to 6 s");
        end

        function theFirstEndlessRunIsLimitedAndTheNextFlightIsNot(testCase)
            % Through the InitFcn of the model. Batch MATLAB has no Stop button: TimeOut ends the run, and the log stays.
            m = testCase.Model; stop = get_param(m, "StopTime");
            step = @(out) median(diff(out.logsout.get("x_k").Values.Time));
            set_param(m, "StopTime", "inf");
            testCase.verifyEqual(step(sim(m, "ReturnWorkspaceOutputs", "on", "TimeOut", 2)), 0.002, "AbsTol", 1e-9, "endless");
            set_param(m, "StopTime", stop);
            testCase.verifyEqual(step(sim(m, "StopTime", "0.2", "ReturnWorkspaceOutputs", "on")), 0.00025, "AbsTol", 1e-9, "next flight");
        end

        function noDashboardBlockReadsALimitedSignal(testCase)
            % A signal with a limit is not shown during the run, so a dial or lamp on it would stand still in an endless flight.
            m = testCase.Model; log_window(m, 600);
            rows = get_param(m, "DataLoggingOverride").Signals;
            limited = strings(1, 0);
            for row = reshape(rows([arrayfun(@(r) r.LoggingInfo.LimitDataPoints, rows)]), 1, [])
                limited(end + 1) = string(row.BlockPath.getBlock(1)) + ":" + row.OutputPortIndex; %#ok<AGROW>
            end
            testCase.assertNumElements(limited, numel(rows) - 1, "all but in_contact");
            read = strings(1, 0);
            for type = ["DashboardScope", "CustomWebBlock", "LampBlock"]
                for b = reshape(string(find_system(m, "LookUnderMasks", "all", "MatchFilter", @Simulink.match.allVariants, "BlockType", type)), 1, [])
                    binding = get_param(b, "Binding"); if ~iscell(binding), binding = {binding}; end
                    for s = reshape(binding, 1, [])
                        if isa(s{1}, "Simulink.HMI.SignalSpecification"), read(end + 1) = string(s{1}.BlockPath.getBlock(1)) + ":" + s{1}.OutputPortIndex; end %#ok<AGROW>
                    end
                end
            end
            testCase.assertGreaterThan(numel(read), 40);
            testCase.verifyEmpty(intersect(read, limited));
        end

        function onlyAnEndlessFlightHasALogWindow(testCase)
            m = testCase.Model; mode = @() string(get_param(m, "DataLoggingOverride").LoggingMode);
            testCase.verifyEqual(mode(), "LogAllAsSpecifiedInModel");
            canvas_values(m);   % the InitFcn of the model
            testCase.verifyEqual(mode(), "LogAllAsSpecifiedInModel", "finite stop time");
            stop = get_param(m, "StopTime"); set_param(m, "StopTime", "inf", "Dirty", "off");
            canvas_values(m);
            testCase.verifyEqual(mode(), "OverrideSignals", "endless");
            rows = get_param(m, "DataLoggingOverride").Signals;
            points = dictionary(arrayfun(@(r) string(r.LoggingInfo.LoggingName), rows), arrayfun(@(r) double(r.LoggingInfo.MaxPoints), rows));
            testCase.verifyEqual(points(["x_k", "vehicle_attitude", "vehicle_attitude_setpoint"]), [300001 300001 30001], "10 minutes");
            testCase.verifyEqual(string(get_param(m, "Dirty")), "off");
            set_param(m, "StopTime", stop, "Dirty", "off");
            canvas_values(m);
            testCase.verifyEqual(mode(), "LogAllAsSpecifiedInModel", "taken back");
            testCase.verifyEqual(string(get_param(m, "Dirty")), "off");
            log_window(m, 5); canvas_values(m);
            testCase.verifyEqual(mode(), "OverrideSignals", "an override of somebody else stays");
            foreign = get_param(m, "DataLoggingOverride"); set_param(m, "StopTime", "inf"); canvas_values(m);
            testCase.verifyEqual(get_param(m, "DataLoggingOverride"), foreign, "also in an endless flight");
        end

        function aFlightStoppedEarlyCanBeAnalysed(testCase)
            % The Stop button ends a run before p.n_steps: once before the take-off, once in the air. Too short a run says so.
            old = findall(groot, "Type", "figure", "Name", "Flight analysis"); delete(old);
            testCase.addTeardown(@() delete(findall(groot, "Type", "figure", "Name", "Flight analysis")));
            testCase.addTeardown(@() evalin("base", "clear out"));
            for last = [0.5, 6]
                assignin("base", "out", sim(testCase.Model, "StopTime", string(last), "ReturnWorkspaceOutputs", "on"));
                canvas_action("analyze", testCase.Model);
                fig = findall(groot, "Type", "figure", "Name", "Flight analysis");
                testCase.assertNumElements(fig, 1);
                shown = strjoin(cellfun(@(t) strjoin(string(t)), get(findall(fig, "Type", "text"), "String")));
                testCase.verifyFalse(contains(shown, "NaN"), last + " s");
                chart = findall(fig, "Type", "axes");
                testCase.verifyTrue(any(arrayfun(@(a) isequal(a.XLim, [0 last]), chart)), "the time axis ends with the flight");
                delete(fig);
            end
            assignin("base", "out", sim(testCase.Model, "StopTime", "0.02", "ReturnWorkspaceOutputs", "on"));
            testCase.verifyError(@() canvas_action("analyze", testCase.Model), "canvas_action:tooShort");
        end

        function theLastFlightIsShownWithTheParametersItFlewWith(testCase)
            % A choice in Settings, another flight or an update of the diagram after the flight changes nothing (issue #322).
            m = testCase.Model;
            figures = @() findall(groot, "Type", "figure", "Name", "Flight analysis"); delete(figures());
            testCase.addTeardown(@() delete(figures()));
            testCase.addTeardown(@() evalin("base", "clear out"));
            workspace = get_param(m, "ModelWorkspace");
            [levels, flight] = settings_now(m);
            p = model_p(m); usual = p.propulsion.SIM_GZ_EC_MAX;
            rpm = @(speed) round(frames.radPerSecToRpm(speed));
            p.propulsion.SIM_GZ_EC_MAX = 0.9 * usual;
            assignin(workspace, "p", models.tunable(p));
            assignin(workspace, "p_mode", models.pMode(p));
            first = sim(m, "StopTime", "0.2", "ReturnWorkspaceOutputs", "on");
            settings_choose(m, flight, levels);
            testCase.assertEqual(getVariable(workspace, "p").Value.propulsion.SIM_GZ_EC_MAX, usual, "Settings puts its own p");
            testCase.verifyEqual(modelCanvasTest.shownMaximum(m, first), rpm(0.9 * usual), "after a choice in Settings");
            set_param(m, "SimulationCommand", "update");
            testCase.verifyEqual(modelCanvasTest.shownMaximum(m, first), rpm(0.9 * usual), "after an update of the diagram");
            second = sim(m, "StopTime", "0.2", "ReturnWorkspaceOutputs", "on");
            testCase.verifyEqual(modelCanvasTest.shownMaximum(m, second), rpm(usual), "the second flight");
            testCase.verifyEqual(modelCanvasTest.shownMaximum(m, first), rpm(0.9 * usual), "the first flight again");
            both = second.SimulationMetadata.TimingInfo;   % a time that fits the notes of both flights
            both.WallClockTimestampStart = first.SimulationMetadata.TimingInfo.WallClockTimestampStart;
            both.InitializationElapsedWallTime = 1e4;
            made = struct("SimulationMetadata", struct("TimingInfo", both, "ModelInfo", struct("ModelName", char(m))));
            testCase.verifyWarning(@() flown_parameters(m, made), "flown_parameters:unknown", "two flights with different p");
            other = struct("SimulationMetadata", struct("TimingInfo", first.SimulationMetadata.TimingInfo, "ModelInfo", struct("ModelName", 'other')));
            testCase.verifyWarning(@() flown_parameters(m, other), "flown_parameters:unknown", "a result of another model");
            clear flown_parameters
            settings_choose(m, flight, levels);
            set_param(m, "SimulationCommand", "update");
            testCase.verifyWarning(@() flown_parameters(m, made), "flown_parameters:unknown", "Settings and an update leave no note");
            assignin("base", "out", first);
            testCase.verifyWarning(@() canvas_action("analyze", m), "flown_parameters:unknown", "a flight without a note is not shown in silence");
        end

        function aFlightKeepsNoClassInMemory(testCase)
            % The note of the parameters must not keep the enum classes of p loaded after the model is closed (issue #322):
            % projectTest needs them gone.
            modelCanvasTest.unloadClasses();   % before the flight: only what this flight loads may stay loaded
            m = testCase.Model;
            out = sim(m, "StopTime", "0.01", "ReturnWorkspaceOutputs", "on");
            testCase.verifyWarningFree(@() flown_parameters(m, out), "noted, and read once");
            clear out
            modelCanvasTest.unload();
            before = path;
            testCase.addTeardown(@() path(before));
            source = string(fileparts(fileparts(mfilename("fullpath")))) + filesep + "src";
            folders = string(split(before, pathsep));
            folders = folders(folders == source | startsWith(folders, source + filesep));
            testCase.assertNotEmpty(which("propulsion.PropellerModel"));
            rmpath(folders{:});
            testCase.verifyEmpty(which("propulsion.PropellerModel"));
        end

        function aLostNoteStopsNoFlight(testCase)
            % The system may delete temporary files during a long session (issue #322).
            m = testCase.Model;
            clear flown_parameters   % its folder too
            folders = @() dir(fullfile(tempdir, "*_flown_" + matlabProcessID));
            testCase.assertEmpty(folders());
            fly = @() sim(m, "StopTime", "0.01", "ReturnWorkspaceOutputs", "on");
            first = fly();
            made = folders();
            testCase.assertNumElements(made, 1);
            rmdir(fullfile(made.folder, made.name), "s");
            testCase.verifyWarning(@() flown_parameters(m, first), "flown_parameters:unknown");
            pause(1.1)   % the start of a flight is known in whole seconds
            second = fly();
            testCase.verifyWarningFree(@() flown_parameters(m, second), "the next flight is noted again");
            clear flown_parameters
            testCase.verifyEmpty(folders(), "nothing is left behind");
        end

        function theReplayLinkPlaysAndAVideoIsWrittenOnRequest(testCase)
            % #259: the link writes no video and gives MATLAB back at once; the pages open while the replay plays.
            view = @() findall(groot, "Type", "figure", "Tag", "replay3d");
            player = @() timerfindall("Name", "replay3d");
            testCase.addTeardown(@() delete(player()));
            testCase.addTeardown(@() delete(view()));
            testCase.addTeardown(@() evalin("base", "clear out"));
            root = fileparts(fileparts(mfilename("fullpath")));
            videos = @() dir(fullfile(root, "results", "replay_last_run.*"));
            before = videos();
            assignin("base", "out", sim(testCase.Model, "StopTime", "6", "ReturnWorkspaceOutputs", "on"));
            canvas_action("replay", testCase.Model);
            testCase.assertNumElements(player(), 1, "plays on after the call");
            testCase.assertNumElements(view(), 1);
            testCase.verifyEqual(string(view().Visible), "on");
            for page = ["monitor", "charts", "home"]
                canvas_action(page, testCase.Model); pause(0.1);
            end
            % Other pages neither stop nor break the replay: it gets to its last frame, however slow the machine is.
            clock = tic;
            while ~isempty(player()) && toc(clock) < 120, pause(0.05); end
            testCase.verifyEmpty(player(), "the timer is gone at the end");
            testCase.assertNumElements(view(), 1, "the window stays");
            readout = strjoin(string(get(findall(view(), "Type", "text"), "String")));
            testCase.verifySubstring(readout, "t = 6.00 s", "played to the end");
            testCase.verifyEqual(videos(), before, "no video written");
            delete(view());

            for f = reshape(before, 1, [])   % the video of an own flight comes back after the test
                kept = string(tempname);
                movefile(fullfile(f.folder, f.name), kept);
                testCase.addTeardown(@() movefile(kept, fullfile(f.folder, f.name)));
            end
            testCase.addTeardown(@() arrayfun(@(f) delete(fullfile(f.folder, f.name)), videos()));
            m = testCase.Model; %#ok<NASGU> % used in evalc
            text = evalc("canvas_action('video', m)");
            file = extractAfter(strtrim(string(text)), "Video: ");
            testCase.verifyTrue(startsWith(file, fullfile(root, "results", "replay_last_run.")), file);
            testCase.verifyEqual(VideoReader(file).NumFrames, 6 * 30);
            testCase.verifyEmpty(player());
        end

        function everyButtonAndLinkHasAnAction(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            known = string(regexp(fileread(fullfile(root, "tools", "canvas_action.m")), '(?<=case ")\w+', "match"));
            buttons = string(find_system(testCase.Model, "MatchFilter", @Simulink.match.allVariants, "BlockType", "CustomCallbackButton"));
            testCase.assertNotEmpty(buttons);
            code = [string(get_param(buttons, "ClickFcn")); strings(0, 1)];
            for h = modelCanvasTest.annotations(testCase.Model)
                code = [code; string(regexp(string(get_param(h, "Text")), 'matlab:[^"]*', "match"))']; %#ok<AGROW>
            end
            testCase.assertGreaterThan(numel(code), numel(buttons), "links on the canvas");
            for line = code'
                name = regexp(line, "canvas_action\('(\w+)'\)", "tokens", "once");
                target = regexp(line, "open_system\('([^']+)'\)", "tokens", "once");
                testCase.verifyTrue(~isempty(name) && ismember(name, known) ...
                    || ~isempty(target) && getSimulinkBlockHandle(target) ~= -1, line);
            end
        end
    end
end
