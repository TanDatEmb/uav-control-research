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

    methods (Static)
        function paths = blocks()
            % Every block but the hidden content of the MATLAB Function blocks.
            paths = string(find_system(modelDisplayTest.Model, "LookUnderMasks", "none", "Type", "Block"));
            charts = string(find_system(modelDisplayTest.Model, "LookUnderMasks", "none", "SFBlockType", "MATLAB Function"));
            paths = paths(~arrayfun(@(b) any(startsWith(b, charts + "/")), paths))';
        end

        function yes = isSubsystem(block)
            yes = string(get_param(block, "BlockType")) == "SubSystem" && string(get_param(block, "SFBlockType")) == "NONE";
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
            areas = find_system(testCase.Model, "FindAll", "on", "Type", "annotation", "AnnotationType", "area_annotation");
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
                testCase.verifyEqual(string(get_param(mine, "BackgroundColor")), ...
                    string(get_param(areas(1), "BackgroundColor")), "one grey for all areas");
                found(end + 1) = block; %#ok<AGROW>
            end
            testCase.verifyNumElements(areas, numel(found), "no other area");
            testCase.verifyNumElements(found, 6, "scenario g0, vehicle g0 g1, flight_stack g1 g2 g3");
        end

        function everyLineShowsItsName(testCase)
            % A producer names its line; downstream of a subsystem or input port the propagated name is shown.
            for block = testCase.blocks()
                for port = reshape(get_param(block, "PortHandles").Outport, 1, [])
                    named = string(get_param(port, "Name")) ~= "";
                    shown = string(get_param(port, "ShowPropagatedSignals")) == "on";
                    downstream = testCase.isSubsystem(block) || string(get_param(block, "BlockType")) == "Inport";
                    testCase.verifyTrue(named || (downstream && shown), block + "/" + get_param(port, "PortNumber"));
                end
            end
        end

        function linesResolveToTheirSignalObjects(testCase)
            objects = string(fieldnames(models.signalObjects()));
            resolved = strings(0, 1);
            for block = testCase.blocks()
                type = string(get_param(block, "BlockType"));
                if testCase.isSubsystem(block) || type == "Inport" || type == "RateTransition", continue, end
                for port = reshape(get_param(block, "PortHandles").Outport, 1, [])
                    name = string(get_param(port, "Name"));
                    if string(get_param(port, "MustResolveToSignalObject")) == "on"
                        resolved(end + 1, 1) = name; %#ok<AGROW>
                    else
                        testCase.verifyFalse(ismember(name, objects), name + " has an object but does not resolve to it");
                    end
                end
            end
            testCase.verifyEqual(sort(resolved), sort(objects), "one line per signal object");
        end

        function loggedNameIsTheLineName(testCase)
            count = 0;
            for block = testCase.blocks()
                for port = reshape(get_param(block, "PortHandles").Outport, 1, [])
                    if string(get_param(port, "DataLogging")) == "on"
                        testCase.verifyEqual(string(get_param(port, "DataLoggingName")), string(get_param(port, "Name")), block);
                        count = count + 1;
                    end
                end
            end
            testCase.verifyGreaterThan(count, 0);
        end

        function unitsAgree(testCase)
            % D53: a unit conflict or an unknown unit warns while the model compiles.
            testCase.verifyEqual(string(get_param(testCase.Model, "UnitsInconsistencyMsg")), "warning");
            testCase.verifyWarningFree(@() set_param(testCase.Model, "SimulationCommand", "update"));
        end
    end
end
