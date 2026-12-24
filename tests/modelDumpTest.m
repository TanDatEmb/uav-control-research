classdef modelDumpTest < matlab.unittest.TestCase
    % tools/model_dump.m (issue #241): a change that can alter a run, a callback or a logged signal changes the dump, a change
    % of place, size or route does not. An unchanged dump lets a layout PR skip the full check, so a missed change is the
    % worse fault. The seeds run on a small model built here, on every branch, and on the committed model, where each of the
    % eight of the criterion must find its block when the file is the hand-laid one of release/simulink-v1.
    % Nothing is compiled or saved in the repo.

    properties (Constant)
        Fixture = "model_dump_fixture"
        Committed = "uav_first_flight"
    end

    properties (TestParameter)
        % Name = {change of the loaded model m, text of a dump line that must differ}. The first eight are the criterion.
        semantic = struct( ...
            "gotoTag", {{@(m) modelDumpTest.append(m, "Goto", "GotoTag"), "GotoTag = "}}, ...
            "swappedLines", {{@modelDumpTest.swapLines, "line "}}, ...
            "delayStart", {{@(m) modelDumpTest.append(m, "UnitDelay", "InitialCondition"), "InitialCondition = "}}, ...
            "rateTransition", {{@(m) modelDumpTest.toggle(m, "RateTransition", "Integrity"), "Integrity = "}}, ...
            "functionLine", {{@modelDumpTest.editScript, "function "}}, ...
            "portType", {{@(m) modelDumpTest.set(m, "Inport", "OutDataTypeStr", "single"), "OutDataTypeStr = single"}}, ...
            "variantControl", {{@modelDumpTest.editVariant, "VariantControl = "}}, ...
            "buttonCallback", {{@(m) modelDumpTest.append(m, "CustomCallbackButton", "ClickFcn"), "ClickFcn = "}}, ...
            "commentedBlock", {{@(m) modelDumpTest.set(m, "UnitDelay", "Commented", "on"), "Commented = on"}}, ...
            "blockPriority", {{@(m) modelDumpTest.set(m, "UnitDelay", "Priority", "3"), "Priority = 3"}}, ...
            "rareCallback", {{@(m) modelDumpTest.set(m, "UnitDelay", "PreStartFcn", "disp(1)"), "PreStartFcn = disp(1)"}}, ...
            "outportSampleTime", {{@(m) modelDumpTest.set(m, "Outport", "SampleTime", "0.5"), "SampleTime = 0.5"}}, ...
            "stopTime", {{@(m) set_param(m, "StopTime", "123"), "model StopTime = 123"}}, ...
            "configuration", {{@(m) set_param(m, "UnderSpecifiedDataTypeMsg", "error"), "model UnderSpecifiedDataTypeMsg"}}, ...
            "loggedSignal", {{@modelDumpTest.logSignal, "DataLogging = on"}}, ...
            "gaugeSignal", {{@modelDumpTest.bindLamp, "OutputPortIndex 1"}}, ...
            "maskCode", {{@modelDumpTest.maskCode, "MaskInitialization = "}}, ...
            "iconCode", {{@(m) modelDumpTest.icon(m, "assignin('base', 'k', 1); disp('page')"), "mask page : assignin"}}, ...
            "iconTranspose", {{@(m) modelDumpTest.icon(m, "plot([1 2]'); clear all; plot([1 2]')"), "clear all"}}, ...
            "iconSpacedTranspose", {{@(m) modelDumpTest.icon(m, "plot([1 2] '); clear all; % '"), "clear all"}}, ...
            "iconContinued", {{@(m) modelDumpTest.icon(m, "plot([1 2] ..." + newline + "'); clear all; % '"), "clear all"}}, ...
            "iconReturn", {{@(m) modelDumpTest.icon(m, "% look" + char(13) + "clear all"), "clear all"}}, ...
            "linkWithBracket", {{@(m) set_param(modelDumpTest.area(m), "Name", "<a href=""matlab:1 > 0; clear"">go</a>"), "0; clear"}}, ...
            "linkInEntities", {{@(m) set_param(modelDumpTest.area(m), "Name", "<A href='&#109;atlab:clear'>go</A>"), "&#109;atlab:clear"}}, ...
            "linkWithStrayQuote", {{@(m) set_param(modelDumpTest.area(m), "Name", "<a x=1"" href=""matlab:1>0;clear"">go</a>"), "0;clear"}}, ...
            "linkUnclosed", {{@(m) set_param(modelDumpTest.area(m), "Name", "<a href=""matlab:clear"), "matlab:clear"}}, ...
            "partOfConfiguration", {{@(m) set_param(m, "SolverType", "Fixed-step", "SampleTimeConstraint", "Specified", ...
                "SampleTimeProperty", '[0.1 0 1]'), "SampleTimeProperty := (Offset"}}, ...
            "iconShell", {{@(m) modelDumpTest.icon(m, "!touch file"), "mask page : !touch"}}, ...
            "annotationLink", {{@(m) set_param(modelDumpTest.area(m), "Name", "<a href=""matlab:clear"">go</a>"), "matlab:clear"}}, ...
            "annotationClick", {{@modelDumpTest.annotationClick, "ClickFcn = disp(1)"}}, ...
            "functionData", {{@modelDumpTest.dataType, "data "}}, ...
            "functionDataUnit", {{@modelDumpTest.dataUnit, "Unit = (Name = m/s"}}, ...
            "variantOption", {{@(m) set_param(modelDumpTest.first(m, "SubSystem", "Variant", "on"), "AllowZeroVariantControls", "on"), ...
                "EmptyChoice = on"}}, ...
            "busElement", {{@(m) set_param(modelDumpTest.first(m, "Inport", "IsBusElementPort", "on"), "Element", "other"), ...
                "Element = other"}}, ...
            "nameWithoutLine", {{@modelDumpTest.nameFreePort, "name "}}, ...
            "lineWithoutSource", {{@(m) add_line(m + "/page", [600 300; 650 300]), "line nothing in page"}}, ...
            "functionOption", {{@modelDumpTest.saturate, "SaturateOnIntegerOverflow := "}})
        unknown = struct( ...
            "block", {{@(m) add_block("built-in/Gain", m + "/gain"), "model_dump:type"}}, ...
            "link", {{@(m) add_block("simulink/Sources/Ramp", m + "/ramp"), "model_dump:link"}}, ...
            "maskParameter", {{@(m) Simulink.Mask.get(m + "/page").addParameter("Name", "gain", "Value", "1"), "model_dump:value"}}, ...
            "functionTrigger", {{@modelDumpTest.addTrigger, "model_dump:type"}}, ...
            "workspaceVariable", {{@(m) assignin(get_param(m, "ModelWorkspace"), "x", 1), "model_dump:value"}})
        % Name = {change of the layout or look, function that reads it back}; the reading must differ, the dump must not.
        geometric = struct( ...
            "move", {{@(m) modelDumpTest.shift(m, [40 25 40 25]), @(m) get_param(modelDumpTest.first(m, "UnitDelay"), "Position")}}, ...
            "resize", {{@(m) modelDumpTest.shift(m, [0 0 30 20]), @(m) get_param(modelDumpTest.first(m, "UnitDelay"), "Position")}}, ...
            "lineRoute", {{@modelDumpTest.bend, @(m) get_param(modelDumpTest.inputLine(m), "Points")}}, ...
            "flip", {{@(m) set_param(modelDumpTest.first(m, "UnitDelay"), "Orientation", "left"), ...
                @(m) get_param(modelDumpTest.first(m, "UnitDelay"), "Orientation")}}, ...
            "icon", {{@(m) modelDumpTest.icon(m, "image('assignin.svg', [0.1 0.2 0.3 0.4])" + newline + "text(0.5, 0.5, 'it''s', 'Color', 'red') % look"), ...
                @(m) get_param(modelDumpTest.first(m, "SubSystem", "Mask", "on"), "MaskDisplay")}}, ...
            "iconComment", {{@(m) modelDumpTest.icon(m, "% only a remark"), ...
                @(m) get_param(modelDumpTest.first(m, "SubSystem", "Mask", "on"), "MaskDisplay")}}, ...
            "areaTitle", {{@(m) set_param(modelDumpTest.area(m), "Name", "another title"), @(m) get_param(modelDumpTest.area(m), "Name")}}, ...
            "areaResize", {{@modelDumpTest.growArea, @(m) get_param(modelDumpTest.area(m), "Position")}})
    end

    properties
        FixtureFile
    end

    methods (TestClassSetup)
        function setUp(testCase)
            root = string(fileparts(fileparts(mfilename("fullpath"))));
            for folder = ["src", "tools", "tests", "config", "config/vehicle", "config/alloc", "config/ctrl", ...
                    "config/estimator", "config/profiles", "config/env", "config/power"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
            modelDumpTest.close();
            folder = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder;
            testCase.FixtureFile = fullfile(folder, testCase.Fixture + ".slx");
            save_system(modelDumpTest.build(), testCase.FixtureFile);
        end
    end

    methods (TestMethodSetup)
        function closeModels(testCase)
            modelDumpTest.close();
            testCase.addTeardown(@() modelDumpTest.close());
        end
    end

    methods
        function m = fixture(testCase)
            % The small model, loaded from its file: a Dashboard block has its settings only after a save.
            m = testCase.Fixture;
            load_system(testCase.FixtureFile);
        end

        function verifySame(testCase, before, after)
            testCase.verifyEqual(modelDumpTest.changed(before, after), strings(0, 1));
            testCase.verifyTrue(isequal(before, after), "the same lines, each as often");
        end
    end

    methods (Static)
        function close()
            for name = [modelDumpTest.Fixture, modelDumpTest.Committed]
                if bdIsLoaded(name), close_system(name, 0); end
            end
        end

        function m = committed()
            m = modelDumpTest.Committed;
            if bdIsLoaded(m), close_system(m, 0); end
            load_system(fullfile(fileparts(fileparts(mfilename("fullpath"))), "models", m + ".slx"));
        end

        function m = build()
            % Every kind of block the seeds need, one level down under an icon mask as in the hand-laid file.
            m = modelDumpTest.Fixture;
            new_system(m);
            page = m + "/page";
            add_block("built-in/SubSystem", page, "Position", [100 100 300 200]);
            add_block("built-in/Inport", page + "/a", "Position", [20 40 50 54]);
            add_block("built-in/Inport", page + "/b", "Position", [20 90 50 104]);
            add_block("simulink/User-Defined Functions/MATLAB Function", page + "/step", "Position", [120 30 220 120]);
            chart = sfroot().find("-isa", "Stateflow.EMChart", "Path", char(page + "/step"));
            chart.Script = sprintf("function y = step(a, b)\ny = a - 2 * b;\nend");
            add_block("built-in/UnitDelay", page + "/delay", "Position", [280 60 310 90], "InitialCondition", "0", "SampleTime", "0.1");
            add_block("built-in/RateTransition", page + "/rate", "Position", [360 60 400 90], "OutPortSampleTime", "0.2");
            add_block("built-in/Goto", page + "/to", "Position", [450 60 500 90], "GotoTag", "y");
            add_block("built-in/From", page + "/from", "Position", [20 160 70 190], "GotoTag", "y");
            add_block("built-in/Outport", page + "/y", "Position", [120 168 150 182]);
            add_block("simulink/Ports & Subsystems/In Bus Element", page + "/from_bus", "Position", [20 220 50 234], "PortName", "bus", ...
                "Element", "first");
            for pair = ["a/1" "step/1"; "b/1" "step/2"; "step/1" "delay/1"; "delay/1" "rate/1"; "rate/1" "to/1"; "from/1" "y/1"]'
                add_line(page, pair(1), pair(2));
            end
            mask = Simulink.Mask.create(page);
            mask.Display = "disp('page')";
            slot = m + "/slot";
            add_block("simulink/Ports & Subsystems/Variant Subsystem", slot, "Position", [100 260 300 320]);
            add_block("built-in/CustomCallbackButton", m + "/button", "Position", [400 100 500 130]);
            add_block("built-in/LampBlock", m + "/lamp", "Position", [400 160 440 200]);
            add_block("built-in/Area", page + "/loop area", "Position", [100 10 420 140]);
        end

        function lines = changed(before, after)
            lines = [setdiff(before, after); setdiff(after, before)];
        end

        % --- where a seed acts: always the first block of its kind, at any level ---
        function b = first(m, type, varargin)
            b = string(find_system(m, "LookUnderMasks", "all", "MatchFilter", @Simulink.match.allVariants, "BlockType", type, varargin{:}));
            inside = contains(b, "/ ");   % the hidden blocks of a MATLAB Function block have names that start with a space
            if type ~= "SubSystem"
                parents = string(get_param(cellstr(b), "Parent"));
                top = parents == m;
                inside(~top) = inside(~top) | string(get_param(cellstr(parents(~top)), "SFBlockType")) == "MATLAB Function";
            end
            b = b(~inside);
            if isempty(b), error("modelDumpTest:noTarget", "%s has no block of type %s", m, type); end
            b = b(1);
        end

        function chart = chart(m)
            b = modelDumpTest.first(m, "SubSystem", "SFBlockType", "MATLAB Function");
            chart = sfroot().find("-isa", "Stateflow.EMChart", "Path", char(b));
        end

        function line = inputLine(m)
            % A line without branches between two blocks: the one into the first Unit Delay, else into the first Rate Transition.
            for b = [modelDumpTest.first(m, "UnitDelay"), modelDumpTest.first(m, "RateTransition")]
                line = get_param(b, "LineHandles").Inport(1);
                if line ~= -1 && isempty(get_param(line, "LineChildren")) && get_param(line, "LineParent") == -1, return, end
            end
            for line = reshape(find_system(m, "FindAll", "on", "LookUnderMasks", "all", "MatchFilter", @Simulink.match.allVariants, "Type", "line"), 1, [])
                if isempty(get_param(line, "LineChildren")) && get_param(line, "LineParent") == -1 && get_param(line, "DstPortHandle") ~= -1, return, end
            end
            error("modelDumpTest:noTarget", "%s has no line without branches", m);
        end

        function a = area(m)
            a = find_system(m, "FindAll", "on", "LookUnderMasks", "all", "MatchFilter", @Simulink.match.allVariants, ...
                "Type", "annotation", "AnnotationType", "area_annotation");
            if isempty(a), error("modelDumpTest:noTarget", "%s has no area", m); end
            a = a(1);
        end

        % --- the seeds ---
        function set(m, type, name, value)
            set_param(modelDumpTest.first(m, type), name, value);
        end

        function append(m, type, name)
            b = modelDumpTest.first(m, type);
            old = string(get_param(b, name));
            if name == "GotoTag", value = old + "_x"; elseif name == "ClickFcn", value = old + "; disp(1)"; else, value = "2 * (" + old + ")"; end
            set_param(b, name, value);
        end

        function toggle(m, type, name)
            b = modelDumpTest.first(m, type);
            if string(get_param(b, name)) == "on", set_param(b, name, "off"); else, set_param(b, name, "on"); end
        end

        function swapLines(m)
            % The sources of the first two inputs of a MATLAB Function block change places.
            for b = reshape(string(find_system(m, "LookUnderMasks", "all", "MatchFilter", @Simulink.match.allVariants, ...
                    "BlockType", "SubSystem", "SFBlockType", "MATLAB Function")), 1, [])
                in = get_param(b, "PortHandles").Inport;
                if numel(in) < 2 || any(arrayfun(@(p) get_param(p, "Line"), in(1:2)) == -1), continue, end
                source = arrayfun(@(p) get_param(get_param(p, "Line"), "SrcPortHandle"), in(1:2));
                if source(1) == source(2), continue, end
                parent = get_param(b, "Parent");
                for k = 1:2, delete_line(parent, source(k), in(k)); end
                add_line(parent, source(2), in(1));
                add_line(parent, source(1), in(2));
                return
            end
            error("modelDumpTest:noTarget", "%s has no block with two inputs", m);
        end

        function editScript(m)
            chart = modelDumpTest.chart(m);
            chart.Script = char(string(chart.Script) + newline + "% one more line");
        end

        function editVariant(m)
            choices = string(find_system(m, "LookUnderMasks", "all", "MatchFilter", @Simulink.match.allVariants, "BlockType", "SubSystem"));
            control = string(get_param(cellstr(choices), "VariantControl"));
            choices = choices(control ~= ""); control = control(control ~= "");
            if isempty(choices), error("modelDumpTest:noTarget", "%s has no variant choice", m); end
            set_param(choices(1), "VariantControl", control(1) + "_x");
        end

        function logSignal(m)
            port = get_param(modelDumpTest.first(m, "RateTransition"), "PortHandles").Outport(1);
            set_param(port, "DataLogging", "on");
        end

        function bindLamp(m)
            source = Simulink.HMI.SignalSpecification;
            source.BlockPath = Simulink.BlockPath(char(modelDumpTest.first(m, "UnitDelay")));
            source.OutputPortIndex = 1;
            set_param(modelDumpTest.first(m, "LampBlock"), "Binding", source);
        end

        function maskCode(m)
            b = find_system(m, "LookUnderMasks", "all", "MatchFilter", @Simulink.match.allVariants, "BlockType", "SubSystem", "Mask", "on");
            set_param(b{1}, "MaskInitialization", "x = 1;");
        end

        function annotationClick(m)
            a = Simulink.Annotation(char(m), 'click');
            a.ClickFcn = 'disp(1)';
        end

        function dataType(m)
            d = modelDumpTest.chart(m).find("-isa", "Stateflow.Data");
            d(1).DataType = 'single';
        end

        function dataUnit(m)
            d = modelDumpTest.chart(m).find("-isa", "Stateflow.Data");
            d(1).Props.Unit.Name = 'm/s';
        end

        function nameFreePort(m)
            % A name on an output port without a line.
            b = modelDumpTest.first(m, "RateTransition");
            port = get_param(b, "PortHandles").Outport(1);
            if get_param(port, "Line") ~= -1, delete_line(get_param(port, "Line")); end
            set_param(port, "Name", "free");
        end

        function addTrigger(m)
            trigger = Stateflow.Trigger(modelDumpTest.chart(m)); %#ok<NASGU>
        end

        function saturate(m)
            chart = modelDumpTest.chart(m);
            chart.SaturateOnIntegerOverflow = ~chart.SaturateOnIntegerOverflow;
        end

        function shift(m, by)
            b = modelDumpTest.first(m, "UnitDelay");
            set_param(b, "Position", get_param(b, "Position") + by);
        end

        function bend(m)
            line = modelDumpTest.inputLine(m);
            p = get_param(line, "Points");
            x = round(mean(p([1 end], 1)));
            y = p(1, 2) - 45;
            set_param(line, "Points", [p(1, :); x - 5, p(1, 2); x - 5, y; x + 5, y; x + 5, p(end, 2); p(end, :)]);
        end

        function icon(m, drawing)
            set_param(modelDumpTest.first(m, "SubSystem", "Mask", "on"), "MaskDisplay", drawing);
        end

        function growArea(m)
            a = modelDumpTest.area(m);
            set_param(a, "Position", get_param(a, "Position") + [-10 -10 20 30]);
        end
    end

    methods (Test)
        function aSemanticChangeChangesTheDump(testCase, semantic)
            m = testCase.fixture();
            before = model_dump(m);
            semantic{1}(m);
            found = modelDumpTest.changed(before, model_dump(m));
            testCase.verifyTrue(any(contains(found, semantic{2})), "changed lines: " + strjoin(found, newline));
        end

        function aGeometricChangeDoesNot(testCase, geometric)
            m = testCase.fixture();
            [before, place] = deal(model_dump(m), geometric{2}(m));
            geometric{1}(m);
            testCase.assertNotEqual(geometric{2}(m), place, "the seed changed the layout");
            testCase.verifySame(before, model_dump(m));
        end

        function aRepeatedLineCounts(testCase)
            m = testCase.fixture();
            modelDumpTest.annotationClick(m);
            before = model_dump(m);
            modelDumpTest.annotationClick(m);
            after = model_dump(m);
            testCase.verifyNumElements(after, numel(before) + 1);
            testCase.verifyEmpty(modelDumpTest.changed(before, after), "no new text, only one line more");
        end

        function everyPartOfTheConfigurationIsRead(testCase)
            % The names come from the parts of the configuration set, not from the list that the dump starts from.
            m = testCase.fixture();
            dump = model_dump(m);
            list = get_param(m, "ObjectParameters");
            parts = reshape(getActiveConfigSet(m).Components, 1, []);
            while ~isempty(parts)
                part = parts(1);
                parts = [parts(2:end), reshape(part.Components, 1, [])];
                names = setdiff(string(part.getProp)', ["Name", "Description", "Components"]);
                found = arrayfun(@(name) any(contains(dump, " " + name + [" = ", " := "]) & startsWith(dump, "model ")), names);
                fixed = arrayfun(@(name) isfield(list, name) && ismember("read-only", string(list.(name).Attributes)), names);
                testCase.verifyEmpty(names(~found & ~fixed), class(part));
            end
        end

        function theSeedsWorkOnTheCommittedModel(testCase)
            m = modelDumpTest.committed();
            before = model_dump(m);
            handLaid = ~isempty(find_system(m, "SearchDepth", 1, "BlockType", "CustomCallbackButton"));
            missing = strings(1, 0);
            names = string(fieldnames(modelDumpTest.seeds("semantic")))';
            for name = names(1:8)   % the criterion; every load and dump of this file takes seconds
                seed = modelDumpTest.seeds("semantic").(name);
                modelDumpTest.committed();
                try
                    seed{1}(m);
                catch ME
                    if ME.identifier ~= "modelDumpTest:noTarget", rethrow(ME); end
                    missing(end + 1) = name; %#ok<AGROW>
                    continue
                end
                found = modelDumpTest.changed(before, model_dump(m));
                testCase.verifyTrue(any(contains(found, seed{2})), name + ": " + strjoin(extractBefore(found + blanks(200), 200), newline));
            end
            for name = string(fieldnames(modelDumpTest.seeds("geometric")))'
                seed = modelDumpTest.seeds("geometric").(name);
                modelDumpTest.committed();
                place = seed{2}(m);
                seed{1}(m);
                testCase.assertNotEqual(seed{2}(m), place, name + " changed the layout");
                testCase.verifySame(before, model_dump(m));
            end
            if handLaid
                testCase.verifyEmpty(missing, "every seed finds its block in the hand-laid file");
            else
                testCase.verifyEqual(sort(missing), ["buttonCallback", "gotoTag"], "the generated file has no button and no tag");
            end
        end

        function aSavedCopyGivesTheSameDump(testCase)
            for m = [testCase.fixture(), modelDumpTest.committed()]
                before = model_dump(m);
                testCase.verifyEqual(string(get_param(m, "Dirty")), "off", "the dump leaves the model unchanged");
                file = fullfile(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder, m + ".slx");
                save_system(m, file);
                close_system(m, 0);
                load_system(file);
                testCase.verifySame(before, model_dump(m));
            end
        end

        function whatHasNoRuleStopsTheDump(testCase, unknown)
            m = testCase.fixture();
            unknown{1}(m);
            testCase.verifyError(@() model_dump(m), unknown{2});
        end

        function valuesAreWrittenApart(testCase)
            % Two different block values never give the same text. (Simulink itself stores every empty value as [].)
            m = testCase.fixture();
            texts = strings(1, 0);
            for value = {1, true, int8(1), 1 + eps, NaN, Inf, {'a b'}, {'a', 'b'}, ["a", "b"], ["a b", "c"], ["a", "b c"], struct("a", ["x", "y"]), struct("a", "string { x y}"), {'a" "b'}, struct("x", NaN), struct("x", Inf), ...
                    struct("a", 1, "b", 2), struct("a", "1, b 2"), struct(), [], ...
                    '1', '(a 1)', struct("a", 1), struct("e", {{}}), struct("e", []), struct("e", struct("a", {})), {1; 2}, {1, 2}, 'true', '{ "a b"}', ...
                    struct("a", '{ "x"}'), struct("a", {{'x'}}), struct("a", {1, 2}), struct("a", {1; 2}), 'x | Tag = y'}
                set_param(m + "/lamp", "UserData", value{1});
                texts(end + 1) = strjoin(model_dump(m), newline); %#ok<AGROW>
            end
            [~, first, which] = unique(texts);
            twins = find(first(which)' ~= 1:numel(texts));   % each has the same text as an earlier value
            testCase.verifyEmpty(twins, "same text as value " + strjoin(string(first(which(twins))), ", "));
        end
    end

    methods (Static)
        function s = seeds(name)
            % The value of a TestParameter property outside a parameterized method.
            info = ?modelDumpTest;
            s = info.PropertyList(string({info.PropertyList.Name}) == name).DefaultValue;
        end
    end
end
