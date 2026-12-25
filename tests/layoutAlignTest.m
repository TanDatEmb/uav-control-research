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
            set_param(n, "Dirty", "off");   % so that a dry run that dirties the model shows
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
            testCase.verifyGreaterThan(height(plan), 0);
            testCase.verifyFalse(any(plan.Rule == "box"));
            testCase.verifyTrue(all(ismember(plan.Rule, ["level", "pitch"])));
            layout_align(testCase.Name, Apply=true, Verbose=false);
            testCase.verifyEqual(testCase.pos("box"), [300 100 680 200]);   % the box stays
            testCase.verifyEqual(testCase.pos("inA"), [230 118 260 132]);   % port y of a 100 px box with two ports: 125
        end

        function edgesStayOnTheGrid(testCase)
            layout_align(testCase.Name, Target=testCase.Target, Apply=true, Verbose=false);
            for name = ["box" "inA" "inB" "term" "delay" "outY"]
                p = testCase.pos(name);
                testCase.verifyEqual(mod(p([1 3]), 5), [0 0], name);
            end
            testCase.verifyEqual(mod(testCase.pos("box"), 5), [0 0 0 0]);
        end

        function namesWhatItCannotPlace(testCase)
            [~, skipped] = layout_align(testCase.Name, Target=testCase.Target, Verbose=false);
            testCase.verifyEqual(skipped.Block, "ghost");   % the row of another page is not looked at
            testCase.verifyEqual(skipped.Reason, "block not on the page");
        end

        function tagWithTwoReadersStays(testCase)
            n = char(testCase.Name);
            testCase.addChain("box3", [400 560 780 660]);
            add_line(n, "inB/1", "box3/1");   % inB now has two functional readers: W4's business
            before = testCase.pos("inB");
            [plan, skipped] = layout_align(testCase.Name, Apply=true, Verbose=false);
            testCase.verifyFalse(any(plan.Block == "inB"));
            testCase.verifyEqual(skipped.Block(skipped.Block == "inB"), "inB");   % named once, not once per reader
            testCase.verifyTrue(contains(skipped.Reason(skipped.Block == "inB"), "several readers"));
            testCase.verifyEqual(testCase.pos("inB"), before);
        end

        function fromBeforeRateTransitionFollowsIt(testCase)
            n = char(testCase.Name);
            testCase.addChain("box3", [400 560 780 660]);
            add_block("simulink/Signal Routing/From", n + "/fromC", "GotoTag", "c", "Position", [10 600 70 614]);
            add_block("simulink/Signal Attributes/Rate Transition", n + "/rt", "Position", [150 590 190 610]);
            add_line(n, "fromC/1", "rt/1");
            add_line(n, "rt/1", "box3/1");
            layout_align(testCase.Name, Apply=true, Verbose=false);
            testCase.verifyEqual(testCase.pos("rt"), [320 600 360 620]);
            testCase.verifyEqual(testCase.pos("fromC"), [220 603 280 617]);
        end

        function lineToABlockKeepsTheFirstSlotFree(testCase)
            n = char(testCase.Name);
            testCase.addChain("box3", [400 560 780 660]);
            testCase.addChain("box4", [900 560 1280 660]);
            add_block("simulink/Sinks/Terminator", n + "/tt", "Position", [820 700 840 720]);
            add_line(n, "box3/1", "box4/1");
            add_line(n, "box3/1", "tt/1");
            layout_align(testCase.Name, Apply=true, Verbose=false);
            testCase.verifyEqual(testCase.pos("tt"), [840 625 860 645]);   % port y 610, the line keeps slot 0
        end

        function itemsSitTwentyFiveTopToTop(testCase)
            n = char(testCase.Name);
            add_block("simulink/Sinks/Terminator", n + "/dot", "Position", [900 450 910 460]);   % 10 px high, outY is 14
            add_line(n, "box/2", "dot/1");
            % The plan, not the model: Simulink itself moves a 10 px Terminator by 2 px after set_param.
            plan = layout_align(testCase.Name, Target=testCase.Target, Verbose=false);
            dot = plan.New(plan.Block == "dot", :);
            outY = plan.New(plan.Block == "outY", :);
            testCase.verifyEqual(dot(2) - outY(2), 25);   % top to top, whatever the heights
        end

        function fifthItemHasNoSlot(testCase)
            n = char(testCase.Name);
            for k = 1:4
                add_block("simulink/Sinks/Terminator", n + "/t" + k, "Position", [900 450+30*k 920 470+30*k]);
                add_line(n, "box/2", "t" + k + "/1");
            end
            [~, skipped] = layout_align(testCase.Name, Verbose=false);   % outY and four more: five items
            testCase.verifyEqual(sum(skipped.Reason == "no free slot on the output"), 1);
        end

        function tagWidthLandsOnTheGrid(testCase)
            set_param(char(testCase.Name + "/inA"), "Position", [100 40 122 54]);
            layout_align(testCase.Name, Target=testCase.Target, Apply=true, Verbose=false);
            testCase.verifyEqual(testCase.pos("inA"), [240 143 260 157]);
        end

        function maskedPageIsRead(testCase)
            n = char(testCase.Name);
            add_block("simulink/Math Operations/Gain", n + "/box/g", "Position", [300 100 380 140]);
            add_block("simulink/Sources/In1", n + "/box/x", "Position", [10 200 40 214]);
            add_line(n + "/box", "x/1", "g/1");
            Simulink.Mask.create(n + "/box");
            plan = layout_align(n + "/box", Verbose=false);
            testCase.verifyEqual(plan.New(plan.Block == "x", :), [230 113 260 127]);   % level with the port of g at y = 120
        end

        function nonRightBlockIsNamedOnce(testCase)
            set_param(char(testCase.Name + "/box"), "Orientation", "left");
            [~, skipped] = layout_align(testCase.Name, Verbose=false);
            testCase.verifyEqual(skipped.Reason(skipped.Block == "box"), "orientation is not right");
        end

        function targetPageOptionPicksTheRows(testCase)
            plan = layout_align(testCase.Name, Target=testCase.Target, TargetPage="other_page", Verbose=false);
            testCase.verifyEqual(plan.New(plan.Block == "box", :), [0 0 50 50]);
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
            testCase.verifyError(@() layout_align(testCase.Name, Target=testCase.Target, TargetPage="nothing"), "layout_align:target");
            testCase.verifyError(@() layout_align(testCase.Name + "/inA"), "layout_align:page");
        end
    end

    methods
        function addChain(testCase, name, position)
            % A subsystem with one input and one output joined inside.
            n = char(testCase.Name);
            add_block("built-in/Subsystem", n + "/" + name, "Position", position);
            add_block("simulink/Sources/In1", n + "/" + name + "/i");
            add_block("simulink/Sinks/Out1", n + "/" + name + "/o");
            add_line(n + "/" + name, "i/1", "o/1");
        end

        function p = pos(testCase, name)
            p = get_param(char(testCase.Name + "/" + name), "Position");
        end

        function all = positions(testCase)
            blocks = string(find_system(char(testCase.Name), "SearchDepth", 1, "Type", "Block"));
            all = cell2mat(arrayfun(@(b) get_param(char(b), "Position"), blocks, UniformOutput=false));
        end
    end
end
