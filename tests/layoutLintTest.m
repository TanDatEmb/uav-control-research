classdef layoutLintTest < matlab.unittest.TestCase
%LAYOUTLINTTEST The layout lint of ADR-0008 (issue #242): a clean fixture gives no finding, and one seeded fault per
%   rule gives exactly one finding, of that rule. The fixture is data (tools/layout_item.m), so no model is opened.
%   Rules without a fault: A12 and I9 (covered by I3 and W1/W2), K6 (covered by K1), Q2 and Q10 (process rules).

    properties (TestParameter)
        fault = layoutLintTest.faults()
    end

    methods (Test)
        function cleanFixtureHasNoFinding(testCase)
            findings = layout_lint(layoutLintTest.clean(), ImageFolder=layoutLintTest.images(testCase));
            testCase.verifyEmpty(findings, "the clean fixture must not give a finding:" + newline + evalc("disp(findings)"));
        end

        function seededFaultGivesItsOwnFinding(testCase, fault)
            pages = fault.apply(layoutLintTest.clean());
            findings = layout_lint(pages, ImageFolder=layoutLintTest.images(testCase));
            testCase.verifyEqual(string(findings.rule)', string(fault.rule), ...
                "fault " + fault.rule + " must give exactly one finding of its own rule:" + newline + evalc("disp(findings)"));
        end

        function exemptionDropsANamedFinding(testCase)
            pages = layoutLintTest.faults().A8.apply(layoutLintTest.clean());
            first = layout_lint(pages, ImageFolder=layoutLintTest.images(testCase));
            ex = table(repmat("A8", height(first), 1), first.page, first.item, VariableNames=["rule", "page", "item"]);
            second = layout_lint(pages, ImageFolder=layoutLintTest.images(testCase), Exemptions=ex);
            testCase.verifyEmpty(second);
        end

        function aListedTagPairIsNoFindingAndOnlyOnItsPage(testCase)
            % W6: the row of layout_tag_pairs names page, producer and consumer. The reverse pair, another page or another rule still counts.
            pages = layoutLintTest.faults().W6.apply(layoutLintTest.clean());
            found = layout_lint(pages, ImageFolder=layoutLintTest.images(testCase));
            testCase.assertEqual(string(found.rule), "W6", "a pair that is not listed is a finding");
            pair = found(:, ["page", "item"]);
            lint = @(list) layout_lint(pages, ImageFolder=layoutLintTest.images(testCase), TagPairs=list);
            testCase.verifyEmpty(lint(pair));
            other = pair;
            other.page = pair.page + "/x";
            testCase.verifyEqual(lint(other), found, "another page");
            back = pair;
            back.item = join(flip(split(pair.item, ">")), ">");
            testCase.verifyEqual(lint(back), found, "the reverse pair");
            two = [found; found];
            two.item(2) = "another>pair";
            testCase.verifyEmpty(lint(two(:, ["page", "item"])), "a longer list");
            testCase.verifyEqual(lint(two(2, ["page", "item"])), found, "a list with another pair hides nothing");
            line = layoutLintTest.faults().W2.apply(layoutLintTest.clean());
            f = layout_lint(line, ImageFolder=layoutLintTest.images(testCase));
            testCase.verifyEqual(layout_lint(line, ImageFolder=layoutLintTest.images(testCase), TagPairs=f(:, ["page", "item"])), f, "the list drops W6 only");
        end

        function theSeriesOfTheWorldComeFromScenarioOnly(testCase)
            % I4 (#349): wind noise and wrench events are signals; the setpoints of a start in the air are a parameter, as the mission plan.
            for c = {"k.wind_white_noise", 1; "k.wrench_events", 1; "k.external_wrench", 1; "p.mass_properties", 1; "k.air", 0; "k.flight_sequence", 0}'
                for change = {"shape", "code", "y = f(" + c{1} + "); persistent s;"; "gains", "value", c{1}}'   % a script, a Constant block
                    pages = layoutLintTest.edit(layoutLintTest.clean(), 1, change{1}, change{2}, change{3});
                    f = layout_lint(pages, ImageFolder=layoutLintTest.images(testCase));
                    testCase.verifyEqual(nnz(f.rule == "I4"), c{2}, change{1} + " " + c{1});
                    for place = ["/scenario", "/scenario/push_events", "/scenario_copy", "/flight_stack/scenario"]
                        pages(1).path = "uav" + place;
                        f = layout_lint(pages, ImageFolder=layoutLintTest.images(testCase));
                        testCase.verifyEqual(nnz(f.rule == "I4"), c{2} * ismember(place, ["/scenario_copy", "/flight_stack/scenario"]), pages(1).path + " " + c{1});
                    end
                end
            end
        end

        function countsGroupByPageAndRule(testCase)
            pages = layoutLintTest.faults().A8.apply(layoutLintTest.clean());
            counts = layout_counts(layout_lint(pages, ImageFolder=layoutLintTest.images(testCase)));
            testCase.verifyEqual(height(counts), 1);
            testCase.verifyEqual(counts.count, 1);
        end

        function aBackLineClearsTheBlocksUnderItsSpanOnly(testCase)
            pages = layoutLintTest.clean();
            tall = layoutLintTest.sub("extra", [2300 70 2680 400], zeros(0, 2), zeros(0, 2), strings(0, 1), strings(0, 1), layout_roles("hex", "#DDEBF7"));
            pages(1).blocks(end + 1) = tall;   % taller than the row, but right of both ends of the back line
            f = layout_lint(pages(1), ImageFolder=layoutLintTest.images(testCase));
            testCase.verifyFalse(any(f.rule == "W1"), "a block beside the line, not under its span, must not move the row");
            under = layoutLintTest.sub("under", [1700 180 2080 400], zeros(0, 2), zeros(0, 2), strings(0, 1), strings(0, 1), layout_roles("hex", "#DDEBF7"));
            pages(1).blocks(end + 1) = under;  % hangs under the far end (same column), lower than the line: the line cuts it
            f = layout_lint(pages(1), ImageFolder=layoutLintTest.images(testCase));
            testCase.verifyTrue(any(f.rule == "W1"), "a block under the span must move the row");
        end

        function theTopPageAreasNeedNoRateLabel(testCase)
            pages = layoutLintTest.clean();
            pages(1).areas(1).label = "Flight software";     % plain label, as on the approved top page
            pages(1).path = "fx"; pages(1).top = true;        % a page without a parent is the top page
            f = layout_lint(pages(1), ImageFolder=layoutLintTest.images(testCase));
            testCase.verifyFalse(any(f.rule == "K2"), "K2 must not apply to the top page");
            other = layoutLintTest.clean();
            other(1).areas(1).label = "Flight software";    % the same label on another page still fails
            f2 = layout_lint(other(1), ImageFolder=layoutLintTest.images(testCase));
            testCase.verifyTrue(any(f2.rule == "K2"));
        end

        function theRotorGroupFunctionAreasNeedNoRateLabel(testCase)
            % the approved drawing labels the three areas of rotor_group by function (ADR-0008 D6, #293); nothing else is exempt
            pages = layoutLintTest.clean();
            pages(1).path = "uav_first_flight/vehicle/physics/rotor_group";
            for label = ["1  Drive: command to shaft speed", "2  Air: speed to thrust and torque", "3  Forces at the hubs, telemetry"]
                pages(1).areas(1).label = label;
                f = layout_lint(pages(1), ImageFolder=layoutLintTest.images(testCase));
                testCase.verifyFalse(any(f.rule == "K2"), "the function area " + label);
            end
            pages(1).areas(1).label = "1  Drive: command to shaft speed";
            wrong = pages; wrong(1).areas(1).label = "1  Drive: command to shaft speed ";
            testCase.verifyTrue(any(layout_lint(wrong(1), ImageFolder=layoutLintTest.images(testCase)).rule == "K2"), "a changed label still fails");
            other = pages; other(1).path = "uav_first_flight/vehicle/physics";
            testCase.verifyTrue(any(layout_lint(other(1), ImageFolder=layoutLintTest.images(testCase)).rule == "K2"), "the same label on another page fails");
        end

        function theFunctionLineMayTakePAndKButTheBodyMayNotPassThemOn(testCase)
            % I5: "function y = shape_block(u, p)" needs p as an argument; "y = f(p, k.gains)" in the body is the finding (#276).
            head = "function y = shape_block(u, p, k)" + newline;
            cases = {head + "y = f(k.gains, p.dt2);", 0; head + "y = f(p, k.gains, p.dt2);", 1; head + "y = f(k, p.dt2);", 1};
            for c = 1:size(cases, 1)
                pages = layoutLintTest.edit(layoutLintTest.clean(), 1, "shape", code=cases{c, 1});
                f = layout_lint(pages(1), ImageFolder=layoutLintTest.images(testCase), Exemptions=layoutLintTest.noExemptions());
                testCase.verifyEqual(nnz(f.rule == "I5"), cases{c, 2}, cases{c, 1});
            end
        end

        function theLabelsOfAFunctionBlockAreItsArgumentsAndKeepTheirNames(testCase)
            % I10 (#278): a label with _prev on a block with code is an argument of the function; on a block without code it is a finding.
            for code = ["", "y = f(k.gains, p.dt2); persistent s;"]
                pages = layoutLintTest.edit(layoutLintTest.clean(), 1, "lone", inLabels="vehicle_local_posit_g1", code=code);
                f = layout_lint(pages(1), ImageFolder=layoutLintTest.images(testCase), Exemptions=layoutLintTest.noExemptions());
                testCase.verifyEqual(nnz(f.rule == "I10"), double(code == ""), "code='" + code + "'");
            end
        end

        function aLineOverTheTopFromFlightStackToMonitorIsExempt(testCase)
            ex = layout_exemptions();
            testCase.verifyTrue(any(ex.rule == "W2" & ex.page == "uav_first_flight" & ex.item == "flight_stack>monitor"));
        end

        function aPortFedByADelayIsInGroupEightWhateverItsName(testCase)
            none = repmat(layout_item("area", "", [0 0 0 0]), 1, 0);
            w = [1 1 1]; k = [0 0 0];
            for feeder = ["UnitDelay", "Gain"]
                d = layout_item("block", "d", feeder, [100 100 140 120], ins=[100 110], outs=[140 110], fill=w, border=k);
                g = layout_item("block", "g", "Goto", [200 100 260 120], ins=[200 110], fill=w, border=k, tag="thrust_sp");
                f = layout_item("block", "f", "From", [300 100 360 120], outs=[360 110], fill=w, border=k, tag="thrust_sp");
                s = layoutLintTest.sub("s", [500 100 880 220], [500 130; 500 190], [880 160], ["vehicle_local_position"; "thrust_sp"], "actuator_motors", w);
                lines = [layout_item("line", [140 110; 200 110], "d", 1, "g", 1), layout_item("line", [360 110; 500 190], "f", 1, "s", 2)];
                f3 = layout_lint(layout_item("page", "fx/flight_stack", [d g f s], lines, none), ImageFolder="", Exemptions=layoutLintTest.noExemptions());
                got = f3(f3.rule == "I3", :);
                if feeder == "UnitDelay"
                    testCase.verifyEmpty(got, "thrust_sp comes from a delay: group 8 after group 2");
                else
                    testCase.verifyEqual(string(got.item)', "s:in", "thrust_sp comes from a Gain: group 1 after group 2");
                end
            end
        end

        function aDelayFedPortBeforeALowerGroupAndAnUnlistedNameAreStillFindings(testCase)
            none = repmat(layout_item("area", "", [0 0 0 0]), 1, 0);
            w = [1 1 1]; k = [0 0 0];
            for feeder = ["UnitDelay", "Delay", "Memory"]
                d = layout_item("block", "d", feeder, [100 100 140 120], ins=[100 110], outs=[140 110], fill=w, border=k);
                for labels = [["thrust_sp"; "vehicle_local_position"], ["not_a_signal"; "vehicle_local_position"]]
                    s = layoutLintTest.sub("s", [500 100 880 220], [500 130; 500 190], [880 160], labels, "actuator_motors", w);
                    lines = layout_item("line", [140 110; 500 130], "d", 1, "s", 1);
                    f3 = layout_lint(layout_item("page", "fx/flight_stack", [d s], lines, none), ImageFolder="", Exemptions=layoutLintTest.noExemptions());
                    got = string(f3.item(f3.rule == "I3"))';
                    if labels(1) == "not_a_signal"
                        testCase.verifyEqual(got, "s:not_a_signal", feeder + ": an unlisted name is a finding on a delay-fed port too");
                    else
                        testCase.verifyEqual(got, "s:in", feeder + ": group 8 before group 2");
                    end
                end
            end
        end

        function twoPortsOfOneNameAreToldApartByTheirOrder(testCase)
            none = repmat(layout_item("area", "", [0 0 0 0]), 1, 0);
            w = [1 1 1]; k = [0 0 0];
            d = layout_item("block", "d", "UnitDelay", [100 100 140 120], ins=[100 110], outs=[140 110], fill=w, border=k);
            % the box has the signal twice: port 1 plain, port 2 delayed, then vehicle_local_position (group 2); only the delayed one is group 8
            labels = ["thrust_sp"; "thrust_sp"; "vehicle_local_position"];
            box = layoutLintTest.sub("box", [500 100 880 260], [500 130; 500 170; 500 210], [880 160], labels, "actuator_motors", w);
            outer = layout_item("page", "fx/flight_stack", [d box], layout_item("line", [140 110; 500 170], "d", 1, "box", 2), none);
            i1 = layout_item("block", "a", "Inport", [10 10 20 20], outs=[20 15], fill=w, border=k, portName="thrust_sp");
            i2 = layout_item("block", "b", "Inport", [10 40 20 50], outs=[20 45], fill=w, border=k, portName="thrust_sp");
            i3 = layout_item("block", "c", "Inport", [10 70 20 80], outs=[20 75], fill=w, border=k, portName="vehicle_local_position");
            s = layoutLintTest.sub("s", [500 100 880 260], [500 130; 500 170; 500 210], [880 160], labels, "actuator_motors", w);
            ln = @(y, src, port) layout_item("line", [20 y; 500 130 + 40 * (port - 1)], src, 1, "s", port);
            inner = layout_item("page", "fx/flight_stack/box", [i1 i2 i3 s], [ln(15, "a", 1) ln(45, "b", 2) ln(75, "c", 3)], none);
            f3 = layout_lint([outer inner], ImageFolder="", Exemptions=layoutLintTest.noExemptions());
            testCase.verifyEqual(string(f3.item(f3.rule == "I3" & f3.page == "fx/flight_stack"))', "box:in", "port 2 is delayed: 1, 8, 2 is not ascending");
            testCase.verifyEqual(string(f3.item(f3.rule == "I3" & f3.page == "fx/flight_stack/box"))', "s:in", "inside, the second Inport carries the delayed signal up from the page above: the order is the same");
        end

        function aDelayOnTheParentPageCountsThroughThePortOfThePage(testCase)
            none = repmat(layout_item("area", "", [0 0 0 0]), 1, 0);
            w = [1 1 1]; k = [0 0 0];
            d = layout_item("block", "d", "UnitDelay", [100 100 140 120], ins=[100 110], outs=[140 110], fill=w, border=k);
            box = layoutLintTest.sub("box", [500 100 880 220], [500 130; 500 190], [880 160], ["vehicle_local_position"; "thrust_sp"], "actuator_motors", w);
            outer = layout_item("page", "fx/flight_stack", [d box], [layout_item("line", [140 110; 500 190], "d", 1, "box", 2)], none);
            i1 = layout_item("block", "vehicle_local_position", "Inport", [10 10 20 20], outs=[20 15], fill=w, border=k);
            i2 = layout_item("block", "thrust_sp", "Inport", [10 40 20 50], outs=[20 45], fill=w, border=k);
            s = layoutLintTest.sub("s", [500 100 880 220], [500 130; 500 190], [880 160], ["vehicle_local_position"; "thrust_sp"], "actuator_motors", w);
            inner = layout_item("page", "fx/flight_stack/box", [i1 i2 s], [layout_item("line", [20 15; 500 130], "vehicle_local_position", 1, "s", 1), layout_item("line", [20 45; 500 190], "thrust_sp", 1, "s", 2)], none);
            f3 = layout_lint([outer inner], ImageFolder="", Exemptions=layoutLintTest.noExemptions());
            testCase.verifyEmpty(f3(f3.rule == "I3", :), "the delay is on the page above, two levels to the port");
        end

        function aDelayCountsThroughTheSlotOfAVariant(testCase)
            % slot is the page of a Variant Subsystem: ports and one choice, no lines; the delay is on the page above.
            none = repmat(layout_item("area", "", [0 0 0 0]), 1, 0); nolines = repmat(layout_item("line", [0 0; 1 1], "", 1, "", 1), 1, 0);
            w = [1 1 1]; k = [0 0 0]; labels = ["vehicle_local_position"; "thrust_sp"];
            d = layout_item("block", "d", "UnitDelay", [100 100 140 120], ins=[100 110], outs=[140 110], fill=w, border=k);
            box = @(name) layoutLintTest.sub(name, [500 100 880 220], [500 130; 500 190], [880 160], labels, "actuator_motors", w);
            i1 = layout_item("block", labels(1), "Inport", [10 10 20 20], outs=[20 15], fill=w, border=k);
            i2 = layout_item("block", labels(2), "Inport", [10 40 20 50], outs=[20 45], fill=w, border=k);
            outer = layout_item("page", "fx/flight_stack", [d box("slot")], layout_item("line", [140 110; 500 190], "d", 1, "slot", 2), none);
            slot = layout_item("page", "fx/flight_stack/slot", [i1 i2 box("choice")], nolines, none);
            inner = layout_item("page", "fx/flight_stack/slot/choice", [i1 i2 box("s")], [layout_item("line", [20 15; 500 130], labels(1), 1, "s", 1), ...
                layout_item("line", [20 45; 500 190], labels(2), 1, "s", 2)], none);
            f3 = layout_lint([outer slot inner], ImageFolder="", Exemptions=layoutLintTest.noExemptions());
            testCase.verifyEmpty(f3(f3.rule == "I3", :), "thrust_sp is delayed: 2, 8 is ascending on every page");
            direct = outer;
            direct.blocks(1) = layout_item("block", "d", "Gain", [100 100 140 120], ins=[100 110], outs=[140 110], fill=w, border=k);
            f3 = layout_lint([direct slot inner], ImageFolder="", Exemptions=layoutLintTest.noExemptions());
            testCase.verifyEqual(sort(string(f3.item(f3.rule == "I3")))', ["choice:in", "s:in", "slot:in"], "no delay: 2, 1 on each page");
        end

        function aDelayInFrontOfItsReaderFedByATagNeedsAReaderOfTheCurrentValue(testCase)
            % producer p1 -> Goto g (tag x); From f1 -> reader r1 (current value); From f2 -> Unit Delay d -> reader r2 (delayed value)
            for variant = ["accepted", "noCurrentReader", "tagFromAnInport", "readerBehindATransition", "loopWithoutDelay", "loopThroughDelay"]
                pages = layoutLintTest.tagDelayPage(variant);
                f = layout_lint(pages, ImageFolder="", Exemptions=layoutLintTest.noExemptions());
                got = f(f.rule == "W5", :);
                switch variant
                    case "accepted", testCase.verifyEmpty(got, "a delay before its reader, fed by a From, with a reader of the current value");
                    case "noCurrentReader", testCase.verifyEqual(string(got.item)', "d", "no reader of the current value: the delay is a finding");
                    case "tagFromAnInport", testCase.verifyEqual(string(got.item)', "d", "the tag is not made by a functional block of this page");
                    case "readerBehindATransition", testCase.verifyTrue(any(string(got.item) == "d"), "a Rate Transition is not a reader of the current value");
                    case "loopWithoutDelay", testCase.verifyEqual(string(got.measured)', "cycle without a delay", "a loop through current readers only");
                    case "loopThroughDelay", testCase.verifyEmpty(got, "the loop closes through the delay");
                end
            end
        end

        function aContainerReadsNothingTheFunctionBlockInsideReadsIt(testCase)
            code = "y = f(p, k.wrench_events, ic.x, k.gains); persistent s;";
            fn = layout_item("block", "fn", "SubSystem", [100 100 480 220], fill=[1 1 1], border=[0 0 0], code=code);
            box = layout_item("block", "box", "SubSystem", [100 100 480 220], fill=[1 1 1], border=[0 0 0], code=code);
            none = repmat(layout_item("area", "", [0 0 0 0]), 1, 0);
            inner = layout_item("page", "t/box", fn, repmat(layout_item("line", [0 0; 1 1], "", 1, "", 1), 1, 0), none);
            outer = layout_item("page", "t", box, repmat(layout_item("line", [0 0; 1 1], "", 1, "", 1), 1, 0), none);
            nothing = table(strings(0, 1), strings(0, 1), strings(0, 1), VariableNames=["rule", "page", "item"]);
            for rule = ["I4" "I5" "I6" "I7"]
                f = layout_lint([outer inner], ImageFolder="", Exemptions=nothing);
                got = f(f.rule == rule, :);
                testCase.verifyEqual(string(got.item)', "fn", "rule " + rule + ": the function block counts, the container does not");
                f = layout_lint(outer, ImageFolder="", Exemptions=nothing);
                got = f(f.rule == rule, :);
                testCase.verifyEqual(string(got.item)', "box", "rule " + rule + ": a block with a script and no page under it is a function block");
            end
        end

        function theBlackDotOfABusElementPortIsNotAK3Finding(testCase)
            none = repmat(layout_item("area", "", [0 0 0 0]), 1, 0);
            nolines = repmat(layout_item("line", [0 0; 1 1], "", 1, "", 1), 1, 0);
            dot = layout_item("block", "dot", "Outport", [100 100 110 110], fill=[0 0 0], border=[0 0 0]);
            big = layout_item("block", "big", "Outport", [100 200 130 214], fill=[0 0 0], border=[0 0 0]);
            f = layout_lint(layout_item("page", "t", [dot big], nolines, none), ImageFolder="", Exemptions=layoutLintTest.noExemptions());
            testCase.verifyEqual(string(f.item(f.rule == "K3"))', "big");
        end

        function aBusElementPortShowsItsPortNameForI1(testCase)
            none = repmat(layout_item("area", "", [0 0 0 0]), 1, 0);
            a = layoutLintTest.sub("a", [100 100 480 220], zeros(0, 2), [480 160], strings(0, 1), "y", [1 1 1]);
            for portName = ["y" "other" ""]
                port = layout_item("block", "y_out", "Outport", [540 155 550 165], ins=[540 160], fill=[0 0 0], border=[0 0 0], portName=portName);
                ln = layout_item("line", [480 160; 540 160], "a", 1, "y_out", 1, name="y");
                f = layout_lint(layout_item("page", "t", [a port], ln, none), ImageFolder="", Exemptions=layoutLintTest.noExemptions());
                testCase.verifyEqual(nnz(f.rule == "I1"), double(portName ~= "y"), "portName='" + portName + "'");
            end
        end

        function theMovedFlightStackSelfLineIsExempt(testCase)
            ex = layout_exemptions();
            testCase.verifyTrue(any(ex.rule == "W2" & ex.page == "uav_first_flight/flight_stack" & ex.item == "mode_and_mission>mode_and_mission"));
        end

        function aDelayInsideABlockDoesNotBreakALoopOnThePage(testCase)
            for delayed = [true false]
                pages = layoutLintTest.loopPages(delayed);
                pages(1).top = false;   % the top page alone looks inside a block for its delay (below, #247)
                f = layout_lint(pages, ImageFolder="", Exemptions=table(strings(0, 1), strings(0, 1), strings(0, 1), VariableNames=["rule", "page", "item"]));
                testCase.verifyEqual(nnz(f.rule == "W5" & f.page == "t"), 1, "a block is atomic: delayed=" + string(delayed));
            end
        end

        function theTopPageLooksInsideASubsystemForItsDelay(testCase)
            % The top page shows no delay block: its loop is closed by a Unit Delay at a port inside a subsystem (Owner, 2026-12-25).
            % Another page needs the delay on the page itself; a top-page loop with no delay inside still fails.
            for delayed = [true false]
                pages = layoutLintTest.loopPages(delayed);
                pages(1).top = true;
                f = layout_lint(pages, ImageFolder="", Exemptions=layoutLintTest.noExemptions());
                testCase.verifyEqual(nnz(f.rule == "W5" & f.page == "t" & f.measured == "cycle without a delay"), double(~delayed), "top page, delay inside: " + string(delayed));
                pages(1).top = false;
                f = layout_lint(pages, ImageFolder="", Exemptions=layoutLintTest.noExemptions());
                testCase.verifyEqual(nnz(f.rule == "W5" & f.page == "t" & f.measured == "cycle without a delay"), 1, "other page: the delay inside does not count: " + string(delayed));
            end
        end

        function aLongSignalNameWidensTheGapOfAnOutputItemAndNoMore(testCase)
            % A4 and A7 (output side): base 60, or more up to 5*ceil((5*L+20)/5)+30 for L characters of the longest line name (10 -> 100).
            for case_ = {"A4", "vehicle_local_position"; "A7", "delay"}'
                [rule, name] = case_{:};
                for L = [0 10]
                    room = 5 * ceil((5 * L + 20) / 5) + 30;
                    for gap = [45 60 65 room room + 5]   % below the base, the base, just over it, the limit, just over the limit; room 50 for no name: only 60 fits
                        base = layoutLintTest.clean();
                        base(1).lines(1).name = string(repmat('x', 1, L));
                        pages = layoutLintTest.move(base, 1, name, gap - 60, 0);
                        f = layout_lint(pages, ImageFolder="", Exemptions=table(strings(0, 1), strings(0, 1), strings(0, 1), VariableNames=["rule", "page", "item"]));
                        found = any(f.rule == rule);
                        want = ~(gap == 60 || (gap > 60 && gap <= room));
                        testCase.verifyEqual(found, want, sprintf("%s L=%d gap=%d (room %d)", rule, L, gap, room));
                    end
                end
            end
        end

        function aLongSignalNameWidensTheGapOfARateTransitionBeforeAReader(testCase)
            % A7 (input side): base 40, or more up to the same limit; A3 (tag) stays exactly 40.
            for L = [0 10]
                room = 5 * ceil((5 * L + 20) / 5) + 30;
                base = layoutLintTest.faultW5rt(layoutLintTest.clean());
                base(1).lines(end).name = string(repmat('x', 1, L));
                for gap = [35 40 45 room room + 5]
                    pages = layoutLintTest.shift(base, 1, "rt", 40 - gap, 0);
                    f = layout_lint(pages, ImageFolder="", Exemptions=table(strings(0, 1), strings(0, 1), strings(0, 1), VariableNames=["rule", "page", "item"]));
                    testCase.verifyEqual(any(f.rule == "A7"), ~(gap == 40 || (gap > 40 && gap <= room)), sprintf("A7 input L=%d gap=%d (room %d)", L, gap, room));
                end
            end
            plain = layoutLintTest.move(layoutLintTest.clean(), 1, "trajectory_setpoint", -5, 0);   % a tag 5 px further left than 40
            plain(1).lines(1).name = "xxxxxxxxxx";
            f = layout_lint(plain, ImageFolder="", Exemptions=table(strings(0, 1), strings(0, 1), strings(0, 1), VariableNames=["rule", "page", "item"]));
            testCase.verifyTrue(any(f.rule == "A3"), "a tag keeps the fixed 40 px");
        end

        function changedBlocksAreFoundAgainstABase(testCase)
            base = layoutLintTest.clean();
            testCase.verifyEmpty(layout_changed(base, base));
            moved = layoutLintTest.faults().A8.apply(base);
            keys = layout_changed(moved, base);
            testCase.verifyEqual(numel(keys), 1);
            found = layout_lint(moved, ImageFolder=layoutLintTest.images(testCase));
            testCase.verifyTrue(endsWith(keys, "|" + found.item(1)));
            testCase.verifyEqual(numel(layout_changed(base, base(1))), numel(base(2).blocks));
        end
    end

    methods (Static)
        function f = images(testCase)
            f = string(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder);
            for n = ["sense", "shape", "act", "lone", "extra"]
                fclose(fopen(fullfile(f, n + ".svg"), "w"));
            end
        end

        function s = faults()
            s = struct();
            add = @(rule, f) struct("rule", rule, "apply", f);
            s.A1 = add("A1", @(p) layoutLintTest.edit(p, 1, "shape", t=75, b=195));
            s.A2 = add("A2", @(p) layoutLintTest.edit(p, 1, "sense", b=130));
            s.A3 = add("A3", @(p) layoutLintTest.move(p, 1, "trajectory_setpoint", 0, -5));
            s.A4 = add("A4", @(p) layoutLintTest.move(p, 1, "vehicle_local_position", 10, 0));
            s.A5 = add("A5", @layoutLintTest.faultA5);
            s.A6 = add("A6", @(p) layoutLintTest.points(p, 1, 3, [760 160; 790 167; 820 160]));
            s.A7 = add("A7", @(p) layoutLintTest.move(p, 1, "delay", 15, 0));
            s.A8 = add("A8", @(p) layoutLintTest.edit(p, 1, "lone", t=332, b=452));
            s.A9 = add("A9", @layoutLintTest.faultA9);
            s.A10 = add("A10", @(p) layoutLintTest.addBlock(p, 1, layoutLintTest.sub("extra", [910 330 1290 450], zeros(0, 2), zeros(0, 2), strings(0, 1), strings(0, 1), layout_roles("hex", "#DDEBF7"))));
            s.A11 = add("A11", @layoutLintTest.faultA11);
            s.A13 = add("A13", @(p) layoutLintTest.move(p, 1, "g_torque", -10, 0));
            s.I1 = add("I1", @(p) layoutLintTest.edit(p, 1, "g_torque", tagVis="global"));
            s.I2 = add("I2", @(p) layoutLintTest.rename(p, 2, "lone", "land_detector"));
            s.I3 = add("I3", @(p) layoutLintTest.edit(p, 2, "sense", outLabels=["vehicle_local_position"; "vehicle_attitude_setpoint"]));
            s.I4 = add("I4", @(p) layoutLintTest.edit(p, 1, "shape", code="y = f(k.gains, k.wrench_events, p.dt2); persistent s;", ...
                footer="k.gains · k.wrench_events · p.dt2 · state"));
            s.I5 = add("I5", @(p) layoutLintTest.edit(p, 1, "shape", code="y = f(p, k.gains, p.dt2); persistent s;"));
            s.I6 = add("I6", @(p) layoutLintTest.edit(p, 1, "shape", footer="k.gains · p.dt2 · p.dt4 · state"));
            s.I7 = add("I7", @(p) layoutLintTest.edit(p, 1, "gains", value="0.25"));
            s.I8 = add("I8", @(p) layoutLintTest.addBlock(p, 1, layoutLintTest.inport("unused", 600)));
            s.K1 = add("K1", @(p) layoutLintTest.edit(p, 1, "shape", fill=layout_roles("hex", "#E2F0D9")));
            s.K2 = add("K2", @layoutLintTest.faultK2);
            s.K3 = add("K3", @(p) layoutLintTest.edit(p, 1, "delay", fill=[0.5 0.5 0.5]));
            s.K4 = add("K4", @(p) layoutLintTest.edit(p, 1, "act", border=layout_roles("hex", "#C0504D")));
            s.K5 = add("K5", @(p) layoutLintTest.edit(p, 1, "lone", fill=[1 1 1]));
            s.TC = add("TC", @(p) layoutLintTest.edit(p, 1, "g_torque", fill=layout_roles("hex", "#EAD1DC")));
            s.I10 = add("I10", @(p) layoutLintTest.edit(p, 1, "lone", inLabels="vehicle_local_posit_g1"));
            s.IC = add("IC", @(p) layoutLintTest.edit(p, 1, "lone", icon="gone.svg"));
            s.W1 = add("W1", @layoutLintTest.faultW1);
            s.W1back = add("W1", @(p) layoutLintTest.points(p, 1, 10, [2175 160; 2200 160; 2200 180; 880 180; 880 160; 900 160]));
            s.W2 = add("W2", @layoutLintTest.faultW2);
            s.W3 = add("W3", @layoutLintTest.faultW3);
            s.W4 = add("W4", @layoutLintTest.faultW4);
            s.W5 = add("W5", @layoutLintTest.faultW5);
            s.W6 = add("W6", @layoutLintTest.faultW6);
            s.W5rt = add("W5", @layoutLintTest.faultW5rt);
            s.A1column = add("A1", @(p) layoutLintTest.shift(p, 1, ["lone", "lone_a", "lone_b"], 40, 0));
            s.A14 = add("A14", @layoutLintTest.faultA14);
            s.W5rtGoto = add("W5", @layoutLintTest.faultW5rtGoto);
            s.A4low = add("A4", @(p) layoutLintTest.move(p, 1, "vehicle_local_position", -15, 0));   % gap 45: out of the old 50 to 150 window
            s.A13far = add("A13", @(p) layoutLintTest.move(p, 1, "g_torque", 20, 0));                 % gap 160
            s.A6bends = add("A6", @(p) layoutLintTest.points(p, 1, 3, [760 160; 790 160; 790 170; 810 170; 810 160; 820 160]));
        end
    end

    % ---- the fixture ----------------------------------------------------------------------------------------
    methods (Static)
        function t = noExemptions()
            t = table(strings(0, 1), strings(0, 1), strings(0, 1), VariableNames=["rule", "page", "item"]);
        end

        function pages = clean()
            blue = layout_roles("hex", "#DDEBF7"); tagBlue = layout_roles("hex", "#BDD7EE");
            black = [0 0 0]; white = [1 1 1];
            box = @(name, l, t, r, b, ins, outs, inL, outL) layoutLintTest.sub(name, [l t r b], ins, outs, inL, outL, blue);
            blocks = [ ...
                box("sense", 380, 70, 760, 190, [380 130], [760 100; 760 160], "trajectory_setpoint", ...
                    ["vehicle_attitude_setpoint"; "vehicle_local_position"]), ...
                box("shape", 900, 70, 1280, 190, [900 100; 900 160], [1280 100; 1280 160], ...
                    ["vehicle_attitude_setpoint"; "vehicle_angular_velocity"], ["rates_sp"; "torque_sp"]), ...
                box("act", 1700, 70, 2080, 190, [1700 100; 1700 160], [2080 100; 2080 160], ["rates_sp"; "unallocated_torque"], ...
                    ["actuator_motors"; "vehicle_angular_velocity"]), ...
                box("lone", 380, 330, 760, 450, [380 360], [760 360; 760 420], "vehicle_local_position", strings(0, 1)), ...
                layout_item("block", "gains", "Constant", [380 480 470 510], outs=[470 495], fill=blue, border=black, ...
                    value="k.gains"), ...
                layout_item("block", "trajectory_setpoint", "Inport", [310 123 340 137], outs=[340 130], fill=white, border=black), ...
                layout_item("block", "vehicle_local_position", "Outport", [820 155 830 165], ins=[820 160], fill=white, border=black), ...
                layout_item("block", "delay", "UnitDelay", [1340 88 1375 112], ins=[1340 100], outs=[1375 100], fill=white, border=black), ...
                layout_item("block", "delay2", "UnitDelay", [2140 148 2175 172], ins=[2140 160], outs=[2175 160], fill=white, border=black), ...
                layout_item("block", "g_torque", "Goto", [1420 153 1480 167], ins=[1420 160], tag="torque_sp", tagVis="local", ...
                    fill=tagBlue, border=black), ...
                layout_item("block", "f_torque", "From", [1560 153 1660 167], outs=[1660 160], tag="torque_sp", fill=tagBlue, border=black), ...
                layout_item("block", "actuator_motors", "Outport", [2140 95 2150 105], ins=[2140 100], fill=white, border=black), ...
                layout_item("block", "lone_a", "Outport", [820 355 830 365], ins=[820 360], fill=white, border=black), ...
                layout_item("block", "lone_b", "Outport", [820 415 830 425], ins=[820 420], fill=white, border=black)];
            blocks(2).code = "y = f(k.gains, p.dt2); persistent s;";
            blocks(2).footer = "k.gains · p.dt2 · state";
            ln = @(pts, s, sp, d, dp) layout_item("line", pts, s, sp, d, dp);
            lines = [ ...
                ln([340 130; 380 130], "trajectory_setpoint", 1, "sense", 1), ...                 % 1
                ln([760 100; 900 100], "sense", 1, "shape", 1), ...                                  % 2
                ln([760 160; 820 160], "sense", 2, "vehicle_local_position", 1), ...                 % 3
                ln([1280 100; 1340 100], "shape", 1, "delay", 1), ...                                % 4
                ln([1375 100; 1700 100], "delay", 1, "act", 1), ...                                  % 5
                ln([1280 160; 1420 160], "shape", 2, "g_torque", 1), ...                             % 6
                ln([1660 160; 1700 160], "f_torque", 1, "act", 2), ...                               % 7
                ln([2080 100; 2140 100], "act", 1, "actuator_motors", 1), ...                        % 8
                ln([2080 160; 2140 160], "act", 2, "delay2", 1), ...                                 % 9
                ln([2175 160; 2200 160; 2200 230; 880 230; 880 160; 900 160], "delay2", 1, "shape", 2), ...   % 10 back line
                ln([760 360; 820 360], "lone", 1, "lone_a", 1), ...                                % 11
                ln([760 420; 820 420], "lone", 2, "lone_b", 1)];                                   % 12
            areas = layout_item("area", "Logic  ·  500 Hz  ·  2 ms", [350 40 2200 300], fill=layout_roles("rate", 2));
            p1 = layout_item("page", "fx/stack", blocks, lines, areas);
            % the same blocks as a page of the flight software: the I2 and I3 rules look at that path
            p2 = p1; p2.path = "fx/flight_stack/position_loop";
            pages = [p1, p2];
        end

        function pages = tagDelayPage(variant)
            none = repmat(layout_item("area", "", [0 0 0 0]), 1, 0);
            w = [1 1 1]; k = [0 0 0];
            p1 = layoutLintTest.sub("p1", [100 100 480 220], [100 160], [480 160], "u", "x", w);
            g = layout_item("block", "g", "Goto", [560 150 620 170], ins=[560 160], fill=w, border=k, tag="x");
            f1 = layout_item("block", "f1", "From", [100 300 160 320], outs=[160 310], fill=w, border=k, tag="x");
            r1 = layoutLintTest.sub("r1", [300 280 680 400], [300 310], [680 340], "x", "y", w);
            f2 = layout_item("block", "f2", "From", [100 500 160 520], outs=[160 510], fill=w, border=k, tag="x");
            d = layout_item("block", "d", "UnitDelay", [200 500 240 520], ins=[200 510], outs=[240 510], fill=w, border=k);
            r2 = layoutLintTest.sub("r2", [300 480 680 600], [300 510], [680 540], "x", "z", w);
            ln = @(a, sp, b, dp) layout_item("line", [0 0; 1 1], a, sp, b, dp);
            blocks = [p1 g f1 r1 f2 d r2]; lines = [ln("p1", 1, "g", 1), ln("f1", 1, "r1", 1), ln("f2", 1, "d", 1), ln("d", 1, "r2", 1)];
            switch variant
                case "noCurrentReader"
                    blocks(ismember([blocks.name], ["f1" "r1"])) = [];
                    lines = [ln("p1", 1, "g", 1), ln("f2", 1, "d", 1), ln("d", 1, "r2", 1)];
                case "tagFromAnInport"
                    ip = layout_item("block", "ip", "Inport", [10 150 20 170], outs=[20 160], fill=w, border=k);
                    blocks = [ip, blocks(2:end)];
                    lines(1) = ln("ip", 1, "g", 1);
                case "readerBehindATransition"
                    rt = layout_item("block", "rt", "RateTransition", [220 300 260 320], ins=[220 310], outs=[260 310], fill=w, border=k);
                    blocks = [blocks, rt]; blocks = blocks(~ismember([blocks.name], "r1"));
                    lines = [ln("p1", 1, "g", 1), ln("f1", 1, "rt", 1), ln("f2", 1, "d", 1), ln("d", 1, "r2", 1)];
                case "loopWithoutDelay"
                    lines = [lines, ln("r1", 1, "p1", 1)];
                case "loopThroughDelay"
                    lines = [lines, ln("r2", 1, "p1", 1)];
            end
            pages = layout_item("page", "fx/stack", blocks, lines, none);
        end

        function b = sub(name, box, ins, outs, inLabels, outLabels, fill)
            W = box(3) - box(1);
            lo = 4.3 * max([0; strlength(inLabels(:))]) + 12;
            hi = W - 4.3 * max([0; strlength(outLabels(:))]) - 12;
            w = 0.3;
            x = ((lo + hi) / 2 - w * W / 2) / W;
            b = layout_item("block", name, "SubSystem", box, ins=ins, outs=outs, fill=fill, border=[0 0 0], ...
                icon=name + ".svg", iconBox=[x 0.25 w 0.5], inLabels=inLabels, outLabels=outLabels);
        end

        function pages = loopPages(delayed)
            %LOOPPAGES Two blocks that feed each other; block a has a Unit Delay (or a Gain) in front of its output inside.
            w = [1 1 1]; k = [0 0 0];
            a = layoutLintTest.sub("a", [100 100 480 220], [100 160], [480 160], "u", "y", w);
            b = layoutLintTest.sub("b", [600 100 980 220], [600 160], [980 160], "y", "u", w);
            la = layout_item("line", [480 160; 540 160; 540 80; 60 80; 60 160; 100 160], "a", 1, "b", 1, fromPort=true);
            la.dst = "b"; la.pts = [480 160; 600 160];
            lb = layout_item("line", [980 160; 1040 160; 1040 260; 60 260; 60 160; 100 160], "b", 1, "a", 1, fromPort=true);
            top = layout_item("page", "t", [a b], [la lb], repmat(layout_item("area", "", [0 0 0 0]), 1, 0));
            type = "UnitDelay"; if ~delayed, type = "Gain"; end
            mid = layout_item("block", "mid", type, [200 150 240 170], ins=[200 160], outs=[240 160], fill=w, border=k);
            out = layout_item("block", "y", "Outport", [300 155 310 165], ins=[300 160], fill=w, border=k);
            in = layout_item("block", "u", "Inport", [100 155 110 165], outs=[110 160], fill=w, border=k);
            inner = layout_item("page", "t/a", [in mid out], [ ...
                layout_item("line", [110 160; 200 160], "u", 1, "mid", 1, fromPort=true), ...
                layout_item("line", [240 160; 300 160], "mid", 1, "y", 1, fromPort=true)], repmat(layout_item("area", "", [0 0 0 0]), 1, 0));
            pages = [top inner];
        end

        function b = inport(name, y)
            b = layout_item("block", name, "Inport", [310 y - 7 340 y + 7], outs=[340 y], fill=[1 1 1], border=[0 0 0]);
        end

        % ---- editing helpers -----------------------------------------------------------------------------
        function pages = edit(pages, k, name, varargin)
            i = find([pages(k).blocks.name] == name, 1);
            for q = 1:2:numel(varargin)
                pages(k).blocks(i).(varargin{q}) = varargin{q + 1};
            end
        end

        function pages = addBlock(pages, k, block)
            pages(k).blocks(end + 1) = block;
        end

        function pages = addLine(pages, k, line)
            pages(k).lines(end + 1) = line;
        end

        function pages = points(pages, k, lineIndex, pts)
            pages(k).lines(lineIndex).pts = pts;
        end

        function pages = rename(pages, k, old, new)
            i = find([pages(k).blocks.name] == old, 1);
            pages(k).blocks(i).name = new;
            for q = 1:numel(pages(k).lines)
                if pages(k).lines(q).src == old, pages(k).lines(q).src = new; end
                if pages(k).lines(q).dst == old, pages(k).lines(q).dst = new; end
            end
        end

        function pages = move(pages, k, name, dx, dy)
            %MOVE Shift a small block and the ends of the lines that touch it.
            pages = layoutLintTest.shift(pages, k, name, dx, dy);
        end

        function pages = shift(pages, k, names, dx, dy)
            names = string(names);
            for n = names
                i = find([pages(k).blocks.name] == n, 1);
                b = pages(k).blocks(i);
                b.l = b.l + dx; b.r = b.r + dx; b.t = b.t + dy; b.b = b.b + dy;
                b.ins = b.ins + [dx dy]; b.outs = b.outs + [dx dy];
                pages(k).blocks(i) = b;
            end
            for q = 1:numel(pages(k).lines)
                L = pages(k).lines(q);
                s = any(L.src == names); e = any(L.dst == names);
                if s && e
                    L.pts = L.pts + [dx dy];
                elseif s
                    L.pts(1, :) = L.pts(1, :) + [dx dy];
                elseif e
                    L.pts(end, :) = L.pts(end, :) + [dx dy];
                end
                pages(k).lines(q) = L;
            end
        end

        function pages = faultA5(pages)
            pages = layoutLintTest.shift(pages, 1, "g_torque", 0, 10);
            pages = layoutLintTest.points(pages, 1, 6, [1280 160; 1350 160; 1350 170; 1420 170]);
        end

        function pages = faultA9(pages)
            i = find([pages(1).blocks.name] == "lone", 1);
            pages(1).blocks(i).outs(2, :) = [760 380];
            pages = layoutLintTest.shift(pages, 1, "lone_b", 0, -40);
            pages = layoutLintTest.points(pages, 1, 12, [760 380; 820 380]);
        end

        function pages = faultA11(pages)
            pages = layoutLintTest.points(pages, 1, 2, [760 100; 830 100; 830 105; 900 105]);
            i = find([pages(1).blocks.name] == "shape", 1);
            pages(1).blocks(i).ins(1, :) = [900 105];
        end

        function pages = faultK2(pages)
            pages(1).areas(1).label = "Logic  ·  500 Hz  ·  3 ms";
        end

        function pages = tagPair(pages, k, src, sp, dst, dp, tag, gx)
            %TAGPAIR A Goto at the output of src and a From at the input of dst, level with their ports.
            bs = pages(k).blocks([pages(k).blocks.name] == src);
            bd = pages(k).blocks([pages(k).blocks.name] == dst);
            ys = bs.outs(sp, 2); yd = bd.ins(dp, 2);
            w = max(90, ceil(6 * (strlength(tag) + 2) / 5) * 5 + 30);
            blue = layout_roles("hex", "#BDD7EE");
            g = "g_" + tag; f = "f_" + tag;
            pages(k).blocks(end + 1) = layout_item("block", g, "Goto", [gx ys - 7 gx + 60 ys + 7], ins=[gx ys], tag=tag, ...
                tagVis="local", fill=blue, border=[0 0 0]);
            pages(k).blocks(end + 1) = layout_item("block", f, "From", [bd.l - 40 - w yd - 7 bd.l - 40 yd + 7], ...
                outs=[bd.l - 40 yd], tag=tag, fill=blue, border=[0 0 0]);
            pages(k).lines(end + 1) = layout_item("line", [bs.r ys; gx ys], src, sp, g, 1);
            pages(k).lines(end + 1) = layout_item("line", [bd.l - 40 yd; bd.l yd], f, 1, dst, dp);
        end

        function pages = faultW1(pages)
            pages(1).lines(2) = [];                      % the line from sense to shape
            pages = layoutLintTest.tagPair(pages, 1, "sense", 1, "shape", 1, "vehicle_attitude_setpoint", 900);
        end

        function pages = faultW2(pages)
            pages = layoutLintTest.addLine(pages, 1, layout_item("line", [760 100; 790 100; 790 300; 350 300; 350 360; 380 360], "sense", 2, "lone", 1));
        end

        function pages = faultW3(pages)
            blue = layout_roles("hex", "#BDD7EE");
            pages = layoutLintTest.addBlock(pages, 1, layout_item("block", "f2", "From", [2200 493 2300 507], outs=[2300 500], ...
                tag="torque_sp", fill=blue, border=[0 0 0]));
            pages = layoutLintTest.addBlock(pages, 1, layout_item("block", "p2", "Outport", [2360 495 2370 505], ins=[2360 500], ...
                fill=[1 1 1], border=[0 0 0]));
            pages = layoutLintTest.addLine(pages, 1, layout_item("line", [2300 500; 2360 500], "f2", 1, "p2", 1));
        end

        function pages = faultW4(pages)
            pages = layoutLintTest.addLine(pages, 1, layout_item("line", [340 130; 360 130; 360 360; 380 360], ...
                "trajectory_setpoint", 1, "lone", 1));
        end

        function pages = faultW5(pages)
            names = [pages(1).blocks.name];
            pages(1).blocks(names == "delay2") = [];
            pages(1).lines(9:10) = [];
            pages = layoutLintTest.addLine(pages, 1, layout_item("line", [2080 160; 2110 160; 2110 230; 880 230; 880 160; 900 160], ...
                "act", 2, "shape", 2));
        end

        function pages = faultW5rt(pages)
            names = [pages(1).blocks.name];
            pages(1).blocks(names == "delay2") = [];
            pages(1).lines(9:10) = [];
            pages = layoutLintTest.addBlock(pages, 1, layout_item("block", "rt", "RateTransition", [825 148 860 172], ins=[825 160], ...
                outs=[860 160], fill=[1 1 1], border=[0 0 0]));
            pages = layoutLintTest.addLine(pages, 1, layout_item("line", [2080 160; 2110 160; 2110 230; 800 230; 800 160; 825 160], "act", 2, "rt", 1));
            pages = layoutLintTest.addLine(pages, 1, layout_item("line", [860 160; 900 160], "rt", 1, "shape", 2));
        end

        function pages = faultW5rtGoto(pages)
            %FAULTW5RTGOTO A Rate Transition on a producer output in front of a Goto does not sit at a consumer input.
            pages(1).blocks(end + 1) = layout_item("block", "rtg", "RateTransition", [1330 148 1365 172], ins=[1330 160], ...
                outs=[1365 160], fill=[1 1 1], border=[0 0 0]);
            pages(1).lines(6) = layout_item("line", [1280 160; 1330 160], "shape", 2, "rtg", 1);
            pages(1).lines(end + 1) = layout_item("line", [1365 160; 1420 160], "rtg", 1, "g_torque", 1);
        end

        function pages = faultA14(pages)
            pages = layoutLintTest.addBlock(pages, 1, layout_item("block", "tt", "Terminator", [830 10 850 30], ins=[830 20], fill=[1 1 1], border=[0 0 0]));
            pages = layoutLintTest.addLine(pages, 1, layout_item("line", [470 495; 830 495; 830 20], "gains", 1, "tt", 1));
        end

        function pages = faultW6(pages)
            pages = layoutLintTest.tagPair(pages, 1, "sense", 1, "lone", 1, "vel_sp", 900);
        end
    end
end
