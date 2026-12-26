classdef layoutExtractTest < matlab.unittest.TestCase
%LAYOUTEXTRACTTEST layout_extract reads a small model as it is and leaves it untouched (issue #242).

    properties
        Name = "lx_fixture"
        Folder
    end

    methods (TestClassSetup)
        function build(testCase)
            root = string(fileparts(fileparts(mfilename("fullpath"))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "tools")));
            testCase.Folder = string(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder);
            n = char(testCase.Name);
            new_system(n);
            add_block("simulink/Sources/Constant", n + "/src", "Position", [100 100 130 120]);
            add_block("simulink/Sinks/Terminator", n + "/end", "Position", [500 100 520 120]);
            add_block("simulink/Sinks/Terminator", n + "/end2", "Position", [500 200 520 220]);
            add_block("built-in/Subsystem", n + "/box", "Position", [250 80 380 160], "BackgroundColor", "[0.866667, 0.921569, 0.968627]");
            add_block("simulink/Sources/In1", n + "/box/in");
            add_block("simulink/Sinks/Out1", n + "/box/out");
            add_line(n + "/box", "in/1", "out/1");
            add_line(n, "src/1", "box/1");
            add_line(n, "box/1", "end/1");
            add_line(n, "box/1", "end2/1", "autorouting", "on");
            add_block("built-in/Area", n + "/Rates  ·  500 Hz  ·  2 ms", "Position", [60 40 560 260]);
            save_system(n, fullfile(testCase.Folder, testCase.Name + ".slx"));
            close_system(n, 0);
        end
    end

    methods (Test)
        function readsBlocksLinesAndFills(testCase)
            pages = layout_extract(fullfile(testCase.Folder, testCase.Name + ".slx"));
            testCase.verifyEqual([pages.path], [testCase.Name, testCase.Name + "/box"]);
            top = pages(1);
            box = top.blocks([top.blocks.name] == "box");
            testCase.verifyEqual([box.l box.t box.r box.b], [250 80 380 160]);
            testCase.verifyEqual(box.fill, [0.866667 0.921569 0.968627], AbsTol=1e-6);
            testCase.verifyEqual(box.inLabels, "in");
            testCase.verifyEqual(box.outLabels, "out");
            testCase.verifyEqual(size(box.ins), [1 2]);
            testCase.verifyEqual(numel(top.lines), 3);   % one polyline per destination, the branch included
            testCase.verifyEqual(sort([top.lines.dst]), sort(["box", "end", "end2"]));
            testCase.verifyEqual(numel(top.areas), 1);
        end

        function leavesTheModelUntouched(testCase)
            file = fullfile(testCase.Folder, testCase.Name + ".slx");
            before = dir(file);
            layout_extract(file);
            testCase.verifyFalse(bdIsLoaded(char(testCase.Name)), "a model that was not loaded is closed again");
            after = dir(file);
            testCase.verifyEqual(after.datenum, before.datenum);
            load_system(file);
            testCase.addTeardown(@() close_system(char(testCase.Name), 0));
            layout_extract(char(testCase.Name));
            testCase.verifyEqual(string(get_param(char(testCase.Name), "Dirty")), "off");
        end

        function neverReadsAnotherLoadedFileOfTheSameName(testCase)
            % Simulink holds one model per name: a base file must not be answered with the model that is open (issue #322).
            n = char(testCase.Name);
            file = fullfile(testCase.Folder, testCase.Name + ".slx");
            folder = string(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder);
            other = fullfile(folder, testCase.Name + ".slx");
            copyfile(file, other);
            load_system(file);
            testCase.addTeardown(@() close_system(n, 0));
            set_param(n + "/box", "Position", [250 80 400 160]);   % an edit that is not saved
            testCase.verifyError(@() layout_extract(other), "layout_extract:otherFile");
            testCase.verifyEqual(string(get_param(n, "FileName")), file, "the loaded model stays");
            testCase.verifyEqual(string(get_param(n, "Dirty")), "on");
            testCase.verifyEqual(get_param(n + "/box", "Position"), [250 80 400 160], "with its edit");
            pages = layout_extract(file);   % the file that is loaded: read as it is in memory
            testCase.verifyEqual(pages(1).blocks([pages(1).blocks.name] == "box").r, 400);
            testCase.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(folder));
            testCase.verifyError(@() layout_extract("./" + testCase.Name + ".slx"), "layout_extract:otherFile", "the relative path of another file");
            testCase.verifyError(@() layout_extract("./" + testCase.Name), "layout_extract:otherFile", "and without extension");
            testCase.verifyError(@() layout_extract(testCase.Name + ".slx"), "layout_extract:otherFile", "a file name in the current folder");
            testCase.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(testCase.Folder));
            testCase.verifyEqual(layout_extract("./" + testCase.Name + ".slx"), pages, "a relative path");
            testCase.verifyEqual(layout_extract(testCase.Name + ".slx"), pages, "a file name");
        end

        function aBusElementPortIsReadByItsPortName(testCase)
            n = "lx_bus";
            new_system(n);
            cleanup = onCleanup(@() close_system(n, 0));
            add_block("built-in/Subsystem", n + "/box", "Position", [100 100 300 200]);
            add_block("simulink/Sources/In Bus Element", n + "/box/in", "PortName", "vehicle_state", "Element", "speed");
            pages = layout_extract(n);
            box = pages(1).blocks([pages(1).blocks.name] == "box");
            testCase.verifyEqual(box.inLabels, "vehicle_state");
            add_block("simulink/Sources/In Bus Element", n + "/box/in2", "Element", "heading");
            add_block("simulink/Sources/In Bus Element", n + "/box/in3", "Element", "yaw");   % in2 and in3 share port 2
            box = layout_extract(n).blocks;
            box = box([box.name] == "box");
            testCase.verifyEqual(box.inLabels, ["vehicle_state"; "InBus"], "two elements of one bus port are one label");
        end

        function aBusElementPortShowsItsElementNotItsPortName(testCase)
            % The signal of a bus element port is its Element; PortName is the name of the port itself (I1 reads it, #296).
            n = "lx_elem";
            new_system(n);
            cleanup = onCleanup(@() close_system(n, 0));
            add_block("built-in/Subsystem", n + "/box", "Position", [100 100 300 200]);
            add_block("simulink/Sinks/Out Bus Element", n + "/box/out", "PortName", "actuator_outputs_data", "Element", "actuator_outputs");
            pages = layout_extract(n);
            found = [];
            for page = pages(:)', found = [found, page.blocks([page.blocks.name] == "out")]; end %#ok<AGROW>
            testCase.verifyEqual(string(found(1).portName), "actuator_outputs");
        end

        function refusesAFlowPageWithoutLines(testCase)
            n = "lx_nolines";
            new_system(n);
            cleanup = onCleanup(@() close_system(n, 0));
            add_block("built-in/Subsystem", n + "/a", "Position", [100 100 200 160]);
            add_block("built-in/Subsystem", n + "/b", "Position", [300 100 400 160]);
            testCase.verifyError(@() layout_extract(n), "layout_extract:noLines");
        end
    end
end
