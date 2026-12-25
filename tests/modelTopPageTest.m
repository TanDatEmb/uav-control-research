classdef modelTopPageTest < matlab.unittest.TestCase
    % The top page of models/uav_first_flight.slx against its approved drawing (page 01, issue #244, ADR-0008): places, line
    % routes, fills and icons. No delay block on this page (Owner, 2026-12-25): cmd_delay breaks the loop one level down, at the output of
    % flight_stack. Reads the file only, nothing is saved.

    properties (Constant)
        Model = "uav_first_flight"
        % Block, left, top, right, bottom, fill of its role (K1).
        Blocks = { ...
            "flight_stack", [70 160 410 320], "#DDEBF7"; ...
            "scenario", [70 460 410 580], "#E2F0D9"; ...
            "vehicle", [590 160 930 640], "#FBE5D6"; ...
            "settings", [590 720 930 800], "#EDEDED"; ...
            "monitor", [1110 160 1450 320], "#EDEDED"; ...
            "flight_analysis", [1110 560 1450 720], "#EDEDED"; ...
            "open_monitor", [1175 350 1385 382], ""; ...
            "open_charts", [1175 750 1385 782], ""}
        Areas = { ...
            "Flight software", [0 100 480 360], [240 246 252]; ...
            "Experiment", [0 380 480 660], [240 247 240]; ...
            "Simulated world", [520 100 1000 660], [253 248 238]; ...
            "Next run: double-click the block to change it", [520 680 1000 820], [245 245 248]; ...
            "Observe", [1040 100 1520 820], [245 245 248]}
        % Source block and port, destination block and port, corner points of the line between its two ends.
        Lines = { ...
            "flight_stack", 2, "vehicle", 1, zeros(0, 2); ...
            "flight_stack", 1, "monitor", 1, [450 200; 450 80; 1020 80; 1020 200]; ...
            "scenario", 1, "vehicle", 2, zeros(0, 2); ...
            "vehicle", 1, "monitor", 2, zeros(0, 2); ...
            "vehicle", 2, "flight_stack", 1, [960 520; 960 670; -20 670; -20 240]}
        Notes = {"Quadcopter flight simulation", [0 0 930 70]; "How to read the lines", [1040 0 1520 70]; "Start here", [0 685 475 820]}
        LabelPx = 4.3   % px per character of a port label (ADR-0008 D1)
        NamePx = 5.75   % px per character in the picture of settings: 137 px measured for 24 characters
    end

    properties (TestParameter)
        % Block, picture, its height in px.
        icon = struct("flight_stack", {{"flight_stack.svg", 60}}, "scenario", {{"scenario.svg", 72}}, ...
            "vehicle", {{"vehicle.svg", 90}}, "settings", {{"settings.svg", 36}}, "monitor", {{"monitor.svg", 80}}, ...
            "flight_analysis", {{"analysis.svg", 90}})
    end

    properties
        File
    end

    methods (TestClassSetup)
        function loadModel(testCase)
            root = string(fileparts(fileparts(mfilename("fullpath"))));
            for folder = ["src", "tools", "config", "config/vehicle", "config/alloc", "config/ctrl", "config/estimator", ...
                    "config/profiles", "config/env", "config/power", "config/scenario", "models/images"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
            testCase.File = fullfile(root, "models", testCase.Model + ".slx");
            testCase.addTeardown(@() bdclose(testCase.Model));
            modelTopPageTest.reload(testCase.File);
        end
    end

    methods (Static)
        function rgb = hex(text)
            rgb = double(hex2dec(reshape(char(extractAfter(text, 1)), 2, [])'))';
        end

        function rgb = fill(h, name)
            rgb = round(255 * sscanf(get_param(h, name), "[%f, %f, %f]"))';   % a colour name gives []
        end
    end

    methods (Static)
        function reload(file)
            if bdIsLoaded(modelTopPageTest.Model), close_system(modelTopPageTest.Model, 0); end
            load_system(file);
        end

        function [box, file] = picture(path)
            % Box of the image command of a mask, [x y w h] of the block, and its file.
            token = regexp(string(get_param(path, "MaskDisplay")), "image\('(\w+\.svg)', \[([^\]]*)\]\)", "tokens", "once");
            assert(numel(token) == 2 && get_param(path, "MaskIconUnits") == "normalized", "no picture on %s", path);
            file = token(1); box = double(split(strtrim(token(2))))';
        end
    end

    methods (Test)
        function blocksAreAtTheirPlaces(testCase)
            found = string(find_system(testCase.Model, "SearchDepth", 1, "Type", "block"));
            testCase.verifyEqual(sort(extractAfter(found, testCase.Model + "/")), sort(string(testCase.Blocks(:, 1))));
            for row = testCase.Blocks'
                path = testCase.Model + "/" + row{1};
                testCase.verifyEqual(get_param(path, "Position"), row{2}, row{1});
                if row{3} ~= ""
                    testCase.verifyEqual(modelTopPageTest.fill(path, "BackgroundColor"), modelTopPageTest.hex(row{3}), row{1});
                end
            end
        end

        function areasAreAtTheirPlaces(testCase)
            found = find_system(testCase.Model, "FindAll", "on", "SearchDepth", 1, "Type", "annotation", "AnnotationType", "area_annotation");
            testCase.verifyEqual(sort(string(get_param(found, "Text"))), sort(string(testCase.Areas(:, 1))));
            for row = testCase.Areas'
                h = found(string(get_param(found, "Text")) == row{1});
                testCase.assertNumElements(h, 1, row{1});
                testCase.verifyEqual(get_param(h, "Position"), row{2}, row{1});
                testCase.verifyEqual(modelTopPageTest.fill(h, "BackgroundColor"), row{3}, row{1});
                testCase.verifyEqual(modelTopPageTest.fill(h, "ForegroundColor"), row{3}, row{1});
            end
        end

        function linesHaveTheirRoutes(testCase)
            found = find_system(testCase.Model, "FindAll", "on", "SearchDepth", 1, "Type", "line");
            testCase.verifyNumElements(found, size(testCase.Lines, 1));
            for row = testCase.Lines'
                name = row{1} + " > " + row{3};
                from = get_param(testCase.Model + "/" + row{1}, "PortHandles").Outport(row{2});
                line = get_param(from, "Line");
                to = get_param(line, "DstPortHandle");
                testCase.verifyEqual(to, get_param(testCase.Model + "/" + row{3}, "PortHandles").Inport(row{4}), name);
                points = get_param(line, "Points");
                testCase.verifyEqual(points(2:end - 1, :), row{5}, "AbsTol", 1e-9, name);
                steps = abs(diff(points));
                testCase.verifyTrue(all(min(steps, [], 2) < 1e-9), name + ": every segment is level or upright");
            end
        end

        function notesAreAtTheirPlaces(testCase)
            % Clear of the areas, of the lines at y = 80 and 670, and of each other.
            found = find_system(testCase.Model, "FindAll", "on", "SearchDepth", 1, "Type", "annotation", "AnnotationType", "note_annotation");
            testCase.verifyNumElements(found, size(testCase.Notes, 1));
            for row = testCase.Notes'
                h = found(contains(string(get_param(found, "Text")), row{1}));
                testCase.assertNumElements(h, 1, row{1});
                testCase.verifyEqual(get_param(h, "Position"), row{2}, row{1});
            end
        end

        function iconSitsBetweenTheLabels(testCase, icon)
            % IC: at most 0.6 of the height and 90 px, undistorted, centred between the longest labels. Read from the file as saved.
            names = fieldnames(testCase.icon);
            block = string(names{cellfun(@(n) isequal(testCase.icon.(n), icon), names)});
            path = testCase.Model + "/" + block;
            [box, file] = modelTopPageTest.picture(path);
            testCase.verifyEqual(file, icon{1});
            at = get_param(path, "Position"); w = at(3) - at(1); h = at(4) - at(2);
            shape = double(regexp(string(fileread(which(file))), 'viewBox="0 0 (\S+) (\S+)"', "tokens", "once"));
            testCase.verifyEqual(box(4) * h, icon{2}, "AbsTol", 0.05);
            testCase.verifyLessThanOrEqual(icon{2}, min(0.6 * h, 90));
            testCase.verifyEqual(box(3) * w / (box(4) * h), shape(1) / shape(2), "RelTol", 0.01, "not distorted");
            testCase.verifyEqual(box(2) + box(4) / 2, 0.5, "AbsTol", 0.001, "middle of the height");
            widest = @(type) max([0; testCase.LabelPx * strlength(string(get_param(find_system(path, "SearchDepth", 1, ...
                "LookUnderMasks", "all", "BlockType", type), "PortName")))]);
            low = widest("Inport") + 12; high = w - widest("Outport") - 12;
            testCase.verifyEqual((box(1) + box(3) / 2) * w, (low + high) / 2, "AbsTol", 1, "between the labels");
            testCase.verifyGreaterThanOrEqual(box(1) * w, low);
            testCase.verifyLessThanOrEqual((box(1) + box(3)) * w, high);
        end

        function settingsTextsStayBesideTheIcon(testCase)
            % canvas_values writes this picture at every start: the file holds the same one, and the longest names fit.
            path = testCase.Model + "/settings";
            testCase.addTeardown(@() modelTopPageTest.reload(testCase.File));
            modelTopPageTest.reload(testCase.File);
            saved = get_param(path, "MaskDisplay");
            canvas_values(testCase.Model);
            testCase.verifyEqual(get_param(path, "MaskDisplay"), saved);
            testCase.verifyEqual(string(get_param(testCase.Model, "Dirty")), "off");
            box = modelTopPageTest.picture(path); at = get_param(path, "Position"); w = at(3) - at(1);
            cases = first_flight_cases();
            sets = ["custom"; string(fieldnames(variant_sets()))];
            longest = [max(strlength([cases.name])), max(strlength(sets))] * testCase.NamePx;
            texts = regexp(saved, "text\(([\d.]+), ([\d.]+), '([^']*)', 'horizontalAlignment', 'center'\)", "tokens");
            testCase.assertNumElements(texts, 4);
            texts = string(vertcat(texts{:}));
            testCase.verifyEqual(texts(:, 3), ["Flight"; "first_flight"; "Model"; "x500_L0"]);
            testCase.verifyEqual(double(texts(:, 2)), [0.7; 0.34; 0.7; 0.34], "name above its value");
            x = double(texts(:, 1))';
            testCase.verifyEqual(x([1 3]), x([2 4]));
            testCase.verifyGreaterThanOrEqual(x(1) * w - longest(1) / 2, 0, "flight inside the block");
            testCase.verifyLessThanOrEqual(x(1) * w + longest(1) / 2, box(1) * w, "flight left of the icon");
            testCase.verifyGreaterThanOrEqual(x(3) * w - longest(2) / 2, (box(1) + box(3)) * w, "model right of the icon");
            testCase.verifyLessThanOrEqual(x(3) * w + longest(2) / 2, w, "model inside the block");
        end
    end
end
