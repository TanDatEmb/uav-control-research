classdef modelTopPageTest < matlab.unittest.TestCase
    % The top page of models/uav_first_flight.slx against its approved drawing (page 01, issue #244, ADR-0008): places, line
    % routes, fills and icons. Until flight_stack swaps its two outputs and cmd_delay comes to this page (#247), the lines out of
    % flight_stack bend and cross once. Reads the file only, nothing is saved.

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
            "flight_stack", 1, "vehicle", 1, [500 200; 500 280]; ...
            "flight_stack", 2, "monitor", 1, [450 280; 450 80; 1020 80; 1020 200]; ...
            "scenario", 1, "vehicle", 2, zeros(0, 2); ...
            "vehicle", 1, "monitor", 2, zeros(0, 2); ...
            "vehicle", 2, "flight_stack", 1, [960 520; 960 670; -20 670; -20 240]}
        LabelPx = 4.3   % px per character of a port label (ADR-0008 D1)
    end

    properties (TestParameter)
        block = {"flight_stack", "scenario", "vehicle", "settings", "monitor", "flight_analysis"}
    end

    methods (TestClassSetup)
        function loadModel(testCase)
            root = string(fileparts(fileparts(mfilename("fullpath"))));
            for folder = ["src", "tools", "config", "config/vehicle", "config/alloc", "config/ctrl", "config/estimator", ...
                    "config/profiles", "config/env", "config/power", "models/images"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, folder)));
            end
            if bdIsLoaded(testCase.Model), close_system(testCase.Model, 0); end
            testCase.addTeardown(@() bdclose(testCase.Model));
            load_system(fullfile(root, "models", testCase.Model + ".slx"));
        end
    end

    methods (Static)
        function rgb = hex(text)
            rgb = double(hex2dec(reshape(char(extractAfter(text, 1)), 2, [])'))';
        end

        function rgb = fill(h, name)
            rgb = round(255 * str2num(get_param(h, name))); %#ok<ST2NM> "[r, g, b]"; a colour name gives []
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

        function notesKeepClear(testCase)
            % The two texts lie outside the areas and above or beside every line of the page.
            found = find_system(testCase.Model, "FindAll", "on", "SearchDepth", 1, "Type", "annotation", "AnnotationType", "note_annotation");
            testCase.verifyNumElements(found, 2);
            boxes = [cell2mat(testCase.Areas(:, 2)); -20 80 1020 80; -20 670 960 670];
            for h = found'
                at = get_param(h, "Position");
                hit = boxes(:, 1) < at(3) & boxes(:, 3) > at(1) & boxes(:, 2) <= at(4) & boxes(:, 4) >= at(2);
                testCase.verifyFalse(any(hit), mat2str(at));
            end
        end

        function iconSitsBetweenTheLabels(testCase, block)
            % IC: at most 0.6 of the height and 90 px, undistorted, centred between the longest labels.
            canvas_values(testCase.Model);   % writes the picture of settings at every start
            path = testCase.Model + "/" + block;
            token = regexp(string(get_param(path, "MaskDisplay")), "image\('(\w+\.svg)', \[([^\]]*)\]\)", "tokens", "once");
            testCase.assertNumElements(token, 2);
            box = double(split(strtrim(token(2))))';
            at = get_param(path, "Position"); w = at(3) - at(1); h = at(4) - at(2);
            size_ = double(regexp(string(fileread(which(token(1)))), 'viewBox="0 0 (\S+) (\S+)"', "tokens", "once"));
            testCase.verifyLessThanOrEqual(box(4) * h, min(0.6 * h, 90) + 0.05);
            testCase.verifyEqual(box(3) * w / (box(4) * h), size_(1) / size_(2), "RelTol", 0.01, "not distorted");
            testCase.verifyEqual(box(2) + box(4) / 2, 0.5, "AbsTol", 0.001, "middle of the height");
            widest = @(type) max([0; testCase.LabelPx * strlength(string(get_param(find_system(path, "SearchDepth", 1, "BlockType", type), "PortName")))]);
            low = widest("Inport") + 12; high = w - widest("Outport") - 12;
            testCase.verifyEqual((box(1) + box(3) / 2) * w, (low + high) / 2, "AbsTol", 1, "between the labels");
            testCase.verifyGreaterThanOrEqual(box(1) * w, low);
            testCase.verifyLessThanOrEqual((box(1) + box(3)) * w, high);
        end
    end
end
