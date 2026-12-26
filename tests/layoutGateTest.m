classdef layoutGateTest < matlab.unittest.TestCase
%LAYOUTGATETEST The rules of the layout ratchet (tools/layout_gate.m) on small tables: each guard bites (ADR-0008 D4, issue #242).

    methods (TestClassSetup)
        function addTools(testCase)
            root = string(fileparts(fileparts(mfilename("fullpath"))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "tools")));
        end
    end

    methods (Test)
        function anOldPageSplitIntoNewPagesMovesFindingsForFree(testCase)
            base = layoutGateTest.counts(["m/a" "A3" 5; "m/a" "A4" 2]);
            cur = layoutGateTest.counts(["m/a" "A3" 1; "m/a/x" "A3" 2; "m/a/y" "A3" 2; "m/a/y" "A4" 2]);
            pages = layoutGateTest.pages(["m/a/x" "m/a" "271"; "m/a/y" "m/a" "271"]);
            testCase.verifyEmpty(layout_gate("rises", cur, base, pages), "5 + 2 findings moved to two new pages, none was added");
        end

        function aRiseInTheSumOfAnOriginAndItsPagesFails(testCase)
            base = layoutGateTest.counts(["m/a" "A3" 5]);
            cur = layoutGateTest.counts(["m/a" "A3" 1; "m/a/x" "A3" 2; "m/a/y" "A3" 3]);
            pages = layoutGateTest.pages(["m/a/x" "m/a" "271"; "m/a/y" "m/a" "271"]);
            t = layout_gate("rises", cur, base, pages);
            testCase.verifyEqual([string(t.group) string(t.rule) string(t.count) string(t.allowed)], ["m/a" "A3" "6" "5"]);
        end

        function aNewRuleOnAMovedPageFailsEvenIfTheOriginHadOthers(testCase)
            base = layoutGateTest.counts(["m/a" "A3" 5]);
            cur = layoutGateTest.counts(["m/a/x" "A4" 1]);
            pages = layoutGateTest.pages(["m/a/x" "m/a" "271"]);
            testCase.verifyEqual(height(layout_gate("rises", cur, base, pages)), 1);
        end

        function aPageWithoutARowIsAloneAndTheOthersFormGroups(testCase)
            pages = layoutGateTest.pages(["m/a/x" "m/a" "271"; "m/b/y" "m/b" "271"; "m/b/y" "m/a" "271"; "m/a/x/z" "m/a/x" "246"]);
            testCase.verifyEqual(layout_gate("group", pages, "m/c"), "m/c");
            for p = ["m/a" "m/a/x" "m/a/x/z" "m/b" "m/b/y"], testCase.verifyEqual(layout_gate("group", pages, p), "m/a", p + " is one group with m/a"); end
        end

        function oneOldPageFeedingTwoGroupsIsOneGroupAndASumOverAllOfThem(testCase)
            base = layoutGateTest.counts(["m/rate" "A3" 3; "m/pos" "A3" 3]);
            pages = layoutGateTest.pages(["m/est" "m/rate" "271"; "m/mode" "m/pos" "271"; "m/stack" "m/rate" "271"; "m/stack" "m/pos" "271"]);
            cur = layoutGateTest.counts(["m/est" "A3" 2; "m/mode" "A3" 2; "m/stack" "A3" 2]);
            testCase.verifyEmpty(layout_gate("rises", cur, base, pages), "6 findings before, 6 after, spread over the group");
            cur = layoutGateTest.counts(["m/est" "A3" 2; "m/mode" "A3" 2; "m/stack" "A3" 3]);
            t = layout_gate("rises", cur, base, pages);
            testCase.verifyEqual([string(t.group) string(t.count) string(t.allowed)], ["m/est" "7" "6"]);
        end

        function anUnlistedFindingOnAMovedBlockFails(testCase)
            F = layoutGateTest.findings(["m/a/x" "A3" "blk"; "m/a/x" "A4" "other"]);
            list = layoutGateTest.list(["m/a/x" "blk" "A3" "246"]);
            s = layout_gate("moved", F, "m/a/x|blk", list);
            testCase.verifyEmpty(s.unlisted, "the A3 finding on blk is on the list");
            s = layout_gate("moved", F, ["m/a/x|blk"; "m/a/x|other"], list);
            testCase.verifyEqual(string(s.unlisted.item), "other");
        end

        function aListRowNamesOneFindingNotEveryFindingOfABlock(testCase)
            F = layoutGateTest.findings(["m/a" "A11" "a>b"; "m/a" "A11" "a>c"; "m/a" "A5" "a:h"]);
            keys = ["m/a|a"; "m/a|b"; "m/a|c"];
            s = layout_gate("moved", F, keys, layoutGateTest.list(["m/a" "a>b" "A11" "246"]));
            testCase.verifyEqual(string(s.unlisted.item)', ["a>c" "a:h"], "a>b is listed; a>c and a:h are new findings on the listed block a");
        end

        function aFindingOnABlockThatDidNotMoveIsNotThisGatesBusiness(testCase)
            F = layoutGateTest.findings(["m/a" "A3" "old"]);
            s = layout_gate("moved", F, "m/a|new", layoutGateTest.list(strings(0, 4)));
            testCase.verifyEmpty(s.unlisted);
        end

        function aListedFindingThatIsGoneIsStaleButOneOnAnUnchangedBlockIsNot(testCase)
            F = layoutGateTest.findings(["m/a/x" "A3" "blk"; "m/a/x" "A3" "old"]);
            list = layoutGateTest.list(["m/a/x" "blk" "A3" "246"; "m/a/x" "blk" "A4" "246"; "m/a/x" "gone" "A3" "249"; "m/a/x" "old" "A3" "249"]);
            s = layout_gate("moved", F, "m/a/x|blk", list);
            testCase.verifyEqual(string(s.stale.item)', ["blk" "gone"], "old still exists, only its block did not change in this PR");
            testCase.verifyEqual(string(s.stale.rule)', ["A4" "A3"]);
        end

        function aColonQualifierIsNotABlockName(testCase)
            F = layoutGateTest.findings(["m/a" "A5" "a:bends"]);
            s = layout_gate("moved", F, "m/a|bends", layoutGateTest.list(strings(0, 4)));
            testCase.verifyEmpty(s.unlisted, "bends is a port qualifier of a, not a block");
            s = layout_gate("moved", F, "m/a|a", layoutGateTest.list(strings(0, 4)));
            testCase.verifyEqual(height(s.unlisted), 1);
        end

        function aListRowNeedsTheRuleOfTheFinding(testCase)
            F = layoutGateTest.findings(["m/a/x" "A5" "blk"]);
            s = layout_gate("moved", F, "m/a/x|blk", layoutGateTest.list(["m/a/x" "blk" "A3" "246"]));
            testCase.verifyEqual(height(s.unlisted), 1);
        end

        function emptyTablesGateNothingAndFailNothing(testCase)
            none = layout_gate("empty", "moved");
            testCase.verifyEmpty(layout_gate("moved", layoutGateTest.findings(strings(0, 3)), strings(0, 1), none).unlisted);
            testCase.verifyEmpty(layout_gate("rises", layoutGateTest.counts(strings(0, 3)), layoutGateTest.counts(strings(0, 3)), layout_gate("empty", "pages")));
        end

        function anEntryWithoutAnOpenIssueIsAnError(testCase)
            list = layoutGateTest.list(["m/a/x" "blk" "A3" "246"; "m/a/x" "b2" "A3" "249"; "m/a/x" "b3" "A3" "249"]);
            seen = containers.Map("KeyType", "double", "ValueType", "double");
            t = layout_gate("issues", list, @(n) layoutGateTest.look(seen, n));
            testCase.verifyEqual(string(t.issue)', ["249" "249"]);
            testCase.verifyEqual(seen(249), 1, "one lookup per issue number, not per row");
            testCase.verifyError(@() layout_gate("issues", layoutGateTest.list(["m/a" "b" "A3" "0"]), @(n) "OPEN"), "layout_gate:number");
            testCase.verifyEqual(height(layout_gate("issues", layoutGateTest.list(["m/a" "b" "A3" "246"]), @(n) "UNKNOWN")), 1, "an unknown state is not open");
        end

        function theListGrowsOnlyOnPagesTheSamePrMoved(testCase)
            old = layoutGateTest.list(["m/a" "x" "A3" "246"]);
            cur = layoutGateTest.list(["m/a" "x" "A3" "246"; "m/a/n" "y" "A3" "246"; "m/z" "w" "A3" "246"; "m/b" "v" "A3" "246"]);
            pagesOld = layoutGateTest.pages(strings(0, 3));
            pagesCur = layoutGateTest.pages(["m/a/n" "m/a" "271"; "m/q" "m/b" "271"]);
            added = layout_gate("added", cur, old);
            testCase.verifyEqual(string(added.item)', ["y" "w" "v"]);
            bad = layout_gate("unbacked", added, pagesCur, pagesOld);
            testCase.verifyEqual(string(bad.item), "w", "y is on a new page, v on the origin of one; w on neither");
        end

        function aRowForAFindingTheBaseModelAlreadyHasIsNotNew(testCase)
            added = layoutGateTest.list(["m/att" "blk" "I5" "276"; "m/att" "blk" "I6" "246"; "m/att" "new" "I5" "276"]);
            same = layoutGateTest.pages(strings(0, 3));
            baseFindings = layoutGateTest.findings(["m/att" "I5" "blk"; "m/att" "I3" "other"]);
            bad = layout_gate("unbacked", added, same, same, baseFindings);
            testCase.verifyEqual(string(bad.item)', ["blk" "new"], "blk I5 is carried; blk I6 and new I5 are findings the base does not have");
            testCase.verifyEqual(string(bad.rule)', ["I6" "I5"]);
            testCase.verifyEqual(height(layout_gate("unbacked", added, same, same)), 3, "without the base findings every row is new");
        end

        function theTablesOnDiskReadAsTables(testCase)
            folder = string(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder);
            writelines(["page,origin,pr"; "m/a/x,m/a,271"], fullfile(folder, "p.csv"));
            writelines("page,item,rule,issue", fullfile(folder, "m.csv"));
            p = layout_gate("read", fullfile(folder, "p.csv"), "pages");
            testCase.verifyEqual([p.page p.origin p.pr], ["m/a/x" "m/a" "271"]);
            m = layout_gate("read", fullfile(folder, "m.csv"), "moved");
            testCase.verifyEqual(height(m), 0);
            testCase.verifyEqual(string(m.Properties.VariableNames), ["page" "item" "rule" "issue"]);
        end

        function aBadTableIsAnError(testCase)
            folder = string(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder);
            f = @(name, lines) writelines(lines, fullfile(folder, name));
            read = @(name, which) @() layout_gate("read", fullfile(folder, name), which);
            testCase.verifyError(read("nothere.csv", "moved"), "layout_gate:missing");
            f("e.csv", ""); testCase.verifyError(read("e.csv", "moved"), "layout_gate:empty");
            f("c.csv", ["page,block,rule,issue"; "m/a,b,A3,1"]); testCase.verifyError(read("c.csv", "moved"), "layout_gate:columns");
            testCase.verifyError(@() layout_gate("read", fullfile(folder, "c.csv"), "mved"), "layout_gate:kind");
            f("d.csv", ["page,origin,pr"; "m/a,m/b,1"; "m/a,m/b,2"]); testCase.verifyError(read("d.csv", "pages"), "layout_gate:repeat");
            f("r.csv", ["page,item,rule,issue"; "m/a,b,A3,1"; "m/a,b,A3,2"]); testCase.verifyError(read("r.csv", "moved"), "layout_gate:repeat");
            f("n.csv", ["page,item,rule,issue"; "m/a,b,A3,"]); testCase.verifyError(read("n.csv", "moved"), "layout_gate:blank");
            for bad = ["0" "-5" "2.5" "NaN" "Inf" "x"]
                f("i.csv", ["page,item,rule,issue"; "m/a,b,A3," + bad]); testCase.verifyError(read("i.csv", "moved"), "layout_gate:number");
            end
            f("s.csv", ["page,origin,pr"; "m/a,m/a,1"]); testCase.verifyError(read("s.csv", "pages"), "layout_gate:cycle");
            f("o.csv", ["page,origin,pr"; "m/a,,1"]); testCase.verifyError(read("o.csv", "pages"), "layout_gate:blank");
        end
    end

    methods (Static, Access = private)
        function s = look(seen, n)
            if isKey(seen, n), seen(n) = seen(n) + 1; else, seen(n) = 1; end %#ok<NASGU>
            s = "OPEN"; if n == 249, s = "CLOSED"; end
        end
        function t = counts(rows)
            t = table(rows(:, 1), rows(:, 2), double(rows(:, 3)), VariableNames=["page", "rule", "count"]);
        end
        function t = pages(rows)
            t = table(rows(:, 1), rows(:, 2), rows(:, 3), VariableNames=["page", "origin", "pr"]);
        end
        function t = findings(rows)
            t = table(rows(:, 1), rows(:, 2), rows(:, 3), VariableNames=["page", "rule", "item"]);
        end
        function t = list(rows)
            if isempty(rows), rows = strings(0, 4); end
            t = table(rows(:, 1), rows(:, 2), rows(:, 3), rows(:, 4), VariableNames=["page", "item", "rule", "issue"]);
        end
    end
end
