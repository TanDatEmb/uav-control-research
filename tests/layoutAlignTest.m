classdef layoutAlignTest < matlab.unittest.TestCase
%LAYOUTALIGNTEST layout_align puts the boxes of a target table and the tags of a page on the grid of ADR-0008, and
%   changes nothing without its Apply flag (issue #243, C3b).

    properties
        Name = "la_fixture"
        Target
    end

    methods (TestClassSetup)
        function paths(testCase)
            root = string(fileparts(fileparts(mfilename("fullpath"))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "tools")));
            testCase.Target = fullfile(root, "tests", "fixtures", "layout_align_blocks.csv");
        end
    end

    methods (TestMethodSetup)
        function build(testCase)
            % Two inputs and two outputs on a box that is 200 px too small for its target; every tag sits wrong.
            n = char(testCase.Name);
            new_system(n);
            testCase.addTeardown(@() close_system(n, 0));
            workspace = get_param(n, "ModelWorkspace");
            workspace.DataSource = "MATLAB Code";
            workspace.MATLABCode = "";
            add_block("built-in/Subsystem", n + "/box", "Position", [301 100 681 200]);
            for k = ["in1" "in2"]
                add_block("simulink/Sources/In1", n + "/box/" + k);
            end
            add_block("simulink/Sinks/Out1", n + "/box/o1");
            add_block("simulink/Sinks/Out1", n + "/box/o2");
            add_line(n + "/box", "in1/1", "o1/1");
            add_line(n + "/box", "in2/1", "o2/1");
            add_block("simulink/Sources/In1", n + "/inA", "Position", [100 40 130 54]);
            add_block("simulink/Sources/In1", n + "/inB", "Position", [103 330 133 344]);
            add_block("simulink/Sinks/Terminator", n + "/term", "Position", [900 40 920 60]);
            add_block("simulink/Discrete/Unit Delay", n + "/delay", "Position", [902 200 942 220]);
            add_block("simulink/Sinks/Out1", n + "/outY", "Position", [905 400 935 414]);
            add_line(n, "inA/1", "box/1");
            add_line(n, "inB/1", "box/2");
            add_line(n, "box/1", "term/1");
            add_line(n, "box/1", "delay/1");
            add_line(n, "box/2", "outY/1");
        end
    end

    methods (Test)
        function dryRunChangesNothing(testCase)
            before = testCase.positions();
            dirty = get_param(char(testCase.Name), "Dirty");
            dumpBefore = model_dump(char(testCase.Name));
            plan = layout_align(testCase.Name, Target=testCase.Target, Verbose=false);
            testCase.verifyGreaterThan(height(plan), 0);
            testCase.verifyEqual(testCase.positions(), before);
            testCase.verifyEqual(get_param(char(testCase.Name), "Dirty"), dirty);
            testCase.verifyEqual(model_dump(char(testCase.Name)), dumpBefore);
        end

        function planNamesEachChange(testCase)
            old = testCase.pos("box");   % Simulink moves a new block onto its own grid
            plan = layout_align(testCase.Name, Target=testCase.Target, Verbose=false);
            row = plan(plan.Block == "box", :);
            testCase.verifyEqual(row.Old, old);
            testCase.verifyEqual(row.New, [300 100 680 300]);
            testCase.verifyEqual(row.Rule, "box");
        end

        function applyPlacesBoxAndTags(testCase)
            layout_align(testCase.Name, Target=testCase.Target, Apply=true, Verbose=false);
            n = testCase.Name;
            testCase.verifyEqual(testCase.pos("box"), [300 100 680 300]);
            % inputs: level with the port, right edge 40 px left of the box
            testCase.verifyEqual(testCase.pos("inA"), [230 143 260 157]);
            testCase.verifyEqual(testCase.pos("inB"), [230 243 260 257]);
            % outputs: the first item level with the port and 60 px right of the box, the next 25 px lower in the same column
            testCase.verifyEqual(testCase.pos("term"), [740 140 760 160]);
            testCase.verifyEqual(testCase.pos("delay"), [740 165 780 185]);
            testCase.verifyEqual(testCase.pos("outY"), [740 243 770 257]);
            ports = get_param(char(n + "/box"), "PortHandles");
            portY = @(port) subsref(get_param(port, "Position"), substruct("()", {2}));   % x of a port sits outside the box
            testCase.verifyEqual(portY(ports.Inport(1)), 150, AbsTol=1);
            testCase.verifyEqual(portY(ports.Outport(2)), 250, AbsTol=1);
        end

        function applyOnlyMovesBlocks(testCase)
            dumpBefore = model_dump(char(testCase.Name));
            layout_align(testCase.Name, Target=testCase.Target, Apply=true, Verbose=false);
            testCase.verifyEqual(model_dump(char(testCase.Name)), dumpBefore);
        end

        function secondRunFindsNothingToDo(testCase)
            layout_align(testCase.Name, Target=testCase.Target, Apply=true, Verbose=false);
            plan = layout_align(testCase.Name, Target=testCase.Target, Verbose=false);
            testCase.verifyEqual(height(plan), 0);
        end

        function withoutTargetOnlyTagsMove(testCase)
            plan = layout_align(testCase.Name, Verbose=false);
            testCase.verifyFalse(any(plan.Rule == "box"));
            testCase.verifyTrue(all(ismember(plan.Rule, ["level", "pitch"])));
        end

        function edgesStayOnTheGrid(testCase)
            layout_align(testCase.Name, Target=testCase.Target, Apply=true, Verbose=false);
            for name = ["box" "inA" "inB" "term" "delay" "outY"]
                p = testCase.pos(name);
                testCase.verifyEqual(mod(p([1 3]), 5), [0 0], name);
            end
        end

        function namesWhatItCannotPlace(testCase)
            [~, skipped] = layout_align(testCase.Name, Target=testCase.Target, Verbose=false);
            testCase.verifyEqual(skipped.Block, "ghost");   % the row of another page is not looked at
            testCase.verifyEqual(skipped.Reason, "block not on the page");
        end

        function tagWithTwoReadersStays(testCase)
            n = char(testCase.Name);
            add_block("simulink/Sinks/Terminator", n + "/term2", "Position", [260 520 280 540]);
            add_line(n, "inB/1", "term2/1");   % inB now has two readers: W4's business
            before = testCase.pos("inB");
            [plan, skipped] = layout_align(testCase.Name, Verbose=false);
            testCase.verifyFalse(any(plan.Block == "inB"));
            testCase.verifyTrue(any(skipped.Block == "inB" & contains(skipped.Reason, "several readers")));
            testCase.verifyEqual(testCase.pos("inB"), before);
        end

        function printsSetParamLines(testCase)
            name = testCase.Name;
            target = testCase.Target;
            text = evalc('layout_align(name, Target=target);');
            testCase.verifyTrue(contains(text, "set_param('la_fixture/box', 'Position', [300 100 680 300])"));
        end

        function badArgumentsError(testCase)
            testCase.verifyError(@() layout_align("no_such_model"), "layout_align:page");
            testCase.verifyError(@() layout_align(testCase.Name, Target="missing.csv"), "layout_align:target");
        end
    end

    methods
        function p = pos(testCase, name)
            p = get_param(char(testCase.Name + "/" + name), "Position");
        end

        function all = positions(testCase)
            blocks = string(find_system(char(testCase.Name), "SearchDepth", 1, "Type", "Block"));
            all = cell2mat(arrayfun(@(b) get_param(char(b), "Position"), blocks, UniformOutput=false));
        end
    end
end
