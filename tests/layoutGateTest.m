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
            testCase.verifyEqual([string(t.origin) string(t.rule) string(t.count) string(t.allowed)], ["m/a" "A3" "6" "5"]);
        end

        function aNewRuleOnAMovedPageFailsEvenIfTheOriginHadOthers(testCase)
            base = layoutGateTest.counts(["m/a" "A3" 5]);
            cur = layoutGateTest.counts(["m/a/x" "A4" 1]);
            pages = layoutGateTest.pages(["m/a/x" "m/a" "271"]);
            testCase.verifyEqual(height(layout_gate("rises", cur, base, pages)), 1);
        end

        function aPageWithoutARowIsItsOwnOrigin(testCase)
            pages = layoutGateTest.pages(["m/a/x" "m/a" "271"]);
            testCase.verifyEqual(layout_gate("origin", pages, "m/b"), "m/b");
            testCase.verifyEqual(layout_gate("origin", pages, "m/a/x"), "m/a");
        end

        function aChainOfMovesReachesTheFirstPage(testCase)
            pages = layoutGateTest.pages(["m/a/x" "m/a" "271"; "m/a/x/z" "m/a/x" "246"]);
            testCase.verifyEqual(layout_gate("origin", pages, "m/a/x/z"), "m/a");
        end

        function aCycleInThePageTableIsAnError(testCase)
            pages = layoutGateTest.pages(["m/a" "m/b" "1"; "m/b" "m/a" "2"]);
            testCase.verifyError(@() layout_gate("origin", pages, "m/a"), "layout_gate:cycle");
        end

        function anUnlistedFindingOnAMovedBlockFails(testCase)
            F = layoutGateTest.findings(["m/a/x" "A3" "blk"; "m/a/x" "A4" "other"]);
            list = layoutGateTest.list(["m/a/x" "blk" "A3" "246"]);
            s = layout_gate("moved", F, "m/a/x|blk", list);
            testCase.verifyEmpty(s.unlisted, "the A3 finding on blk is on the list");
            s = layout_gate("moved", F, ["m/a/x|blk"; "m/a/x|other"], list);
            testCase.verifyEqual(string(s.unlisted.item), "other");
        end

        function aFindingOnABlockThatDidNotMoveIsNotThisGatesBusiness(testCase)
            F = layoutGateTest.findings(["m/a" "A3" "old"]);
            s = layout_gate("moved", F, "m/a|new", layoutGateTest.list(strings(0, 4)));
            testCase.verifyEmpty(s.unlisted);
        end

        function aListedFindingThatIsGoneIsStale(testCase)
            F = layoutGateTest.findings(["m/a/x" "A3" "blk"]);
            list = layoutGateTest.list(["m/a/x" "blk" "A3" "246"; "m/a/x" "blk" "A4" "246"; "m/a/x" "gone" "A3" "249"]);
            s = layout_gate("moved", F, "m/a/x|blk", list);
            testCase.verifyEqual(string(s.stale.rule)', ["A4" "A3"]);
        end

        function aListRowNeedsTheRuleOfTheFinding(testCase)
            F = layoutGateTest.findings(["m/a/x" "A5" "blk"]);
            s = layout_gate("moved", F, "m/a/x|blk", layoutGateTest.list(["m/a/x" "blk" "A3" "246"]));
            testCase.verifyEqual(height(s.unlisted), 1);
        end

        function anEntryWithoutAnOpenIssueIsAnError(testCase)
            list = layoutGateTest.list(["m/a/x" "blk" "A3" "246"; "m/a/x" "b2" "A3" "249"]);
            state = @(n) layoutGateTest.stateOf(n);
            t = layout_gate("issues", list, state);
            testCase.verifyEqual(string(t.issue), "249");
        end

        function theTablesOnDiskReadAsTables(testCase)
            folder = string(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder);
            writelines(["page,origin,pr"; "m/a/x,m/a,271"], fullfile(folder, "p.csv"));
            writelines("page,block,rule,issue", fullfile(folder, "m.csv"));
            p = layout_gate("read", fullfile(folder, "p.csv"), "pages");
            testCase.verifyEqual([p.page p.origin p.pr], ["m/a/x" "m/a" "271"]);
            m = layout_gate("read", fullfile(folder, "m.csv"), "moved");
            testCase.verifyEqual(height(m), 0);
            testCase.verifyEqual(string(m.Properties.VariableNames), ["page" "block" "rule" "issue"]);
            writelines(["page,origin,pr"; "m/a,m/b,1"; "m/a,m/c,2"], fullfile(folder, "d.csv"));
            testCase.verifyError(@() layout_gate("read", fullfile(folder, "d.csv"), "pages"), "layout_gate:repeat");
            writelines(["page,block,rule,issue"; "m/a,b,A3,"], fullfile(folder, "n.csv"));
            testCase.verifyError(@() layout_gate("read", fullfile(folder, "n.csv"), "moved"), "layout_gate:issue");
        end
    end

    methods (Static, Access = private)
        function s = stateOf(n)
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
            t = table(rows(:, 1), rows(:, 2), rows(:, 3), rows(:, 4), VariableNames=["page", "block", "rule", "issue"]);
        end
    end
end
