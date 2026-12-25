classdef layoutRatchetTest < matlab.unittest.TestCase
%LAYOUTRATCHETTEST The own layout lint of the frozen model never gets worse (ADR-0008 D4, issue #242).
%   (a) per page and rule the finding count stays at or under tests/baselines/layout_lint.csv;
%   (b) a block that is new or changed against the base ref has no finding of its own.
%   Base ref: environment UCR_RATCHET_BASE, default origin/release/simulink-v1. L03 and L12 are warnings, not gated.
%   Fails where models/uav_first_flight.slx is absent: it belongs to release/simulink-v1.

    properties
        Root
        Findings
        Pages
    end

    methods (TestClassSetup)
        function lintTheModel(testCase)
            testCase.Root = string(fileparts(fileparts(mfilename("fullpath"))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(testCase.Root, "tools")));
            file = fullfile(testCase.Root, "models", "uav_first_flight.slx");
            testCase.assertTrue(isfile(file), "models/uav_first_flight.slx is missing: this test belongs to release/simulink-v1");
            testCase.assertTrue(isfolder(fullfile(testCase.Root, "models", "images")), "models/images is missing: the IC rule would prove nothing");
            testCase.Pages = layout_extract(file);
            testCase.Findings = layout_lint(testCase.Pages, ImageFolder=fullfile(testCase.Root, "models", "images"));
            testCase.assertGreaterThan(numel([testCase.Pages.lines]), 0, "the extract read no line: the lint would prove nothing");
        end
    end

    methods (Test)
        function countsStayUnderTheBaseline(testCase)
            base = readtable(fullfile(testCase.Root, "tests", "baselines", "layout_lint.csv"), TextType="string");
            pages = layout_gate("read", fullfile(testCase.Root, "tests", "baselines", "layout_pages.csv"), "pages");
            testCase.assertTrue(all(isfinite(base.count) & base.count >= 0 & base.count == round(base.count)), "baseline counts must be whole numbers");
            testCase.assertEqual(numel(unique(base.page + "|" + base.rule)), height(base), "baseline has a repeated (page, rule)");
            cur = layout_counts(testCase.Findings);
            rose = layout_gate("rises", cur, base, pages);
            testCase.verifyEmpty(rose, "findings above the baseline, an old page and the pages that came from it together (origin, rule, count, allowed):" + newline + ...
                strjoin(rose.origin + " " + rose.rule + " " + string(rose.count) + " > " + string(rose.allowed), newline));
        end

        function newOrChangedBlocksAreClean(testCase)
            ref = string(getenv("UCR_RATCHET_BASE"));
            if ref == "", ref = "origin/release/simulink-v1"; end
            [st, base] = system(sprintf('git -C "%s" merge-base -- "%s" HEAD', testCase.Root, ref));
            testCase.assertEqual(st, 0, "cannot find the base " + ref + ": " + string(base));
            base = strtrim(string(base));
            tmp = string(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder);
            file = fullfile(tmp, "uav_first_flight.slx");
            [st, msg] = system(sprintf('git -C "%s" show "%s:models/uav_first_flight.slx" > "%s"', testCase.Root, base, file));
            testCase.assertEqual(st, 0, "cannot read models/uav_first_flight.slx at " + base + ": " + string(msg));
            keys = layout_changed(testCase.Pages, layout_extract(file));
            list = layout_gate("read", fullfile(testCase.Root, "tests", "baselines", "layout_moved.csv"), "moved");
            m = layout_gate("moved", testCase.Findings, keys, list);
            bad = m.unlisted;
            testCase.verifyEmpty(bad, "findings on blocks that are new or moved against " + ref + " (merge base " + base + ") and not on tests/baselines/layout_moved.csv:" + newline + strjoin(bad.page + " " + bad.rule + " " + bad.item, newline));
            testCase.verifyEmpty(m.stale, "entries of tests/baselines/layout_moved.csv without a finding any more: remove them (the list may only shrink):" + newline + strjoin(m.stale.page + " " + m.stale.block + " " + m.stale.rule + " #" + m.stale.issue, newline));
        end

        function everyListedFindingHasAnOpenOwningIssue(testCase)
            list = layout_gate("read", fullfile(testCase.Root, "tests", "baselines", "layout_moved.csv"), "moved");
            if isempty(list), return; end
            [st, ~] = system("gh --version");
            testCase.assertEqual(st, 0, "gh is needed to see whether the owning issues are open");
            bad = layout_gate("issues", list, @(n) layoutRatchetTest.issueState(n));
            testCase.verifyEmpty(bad, "entries of tests/baselines/layout_moved.csv whose owning issue is not open:" + newline + strjoin(bad.page + " " + bad.block + " " + bad.rule + " #" + bad.issue, newline));
        end

        function aFindingOnAChangedBlockIsFound(testCase)
            % end to end: change one block in a copy of the pages, layout_changed names it, and the matching marks its finding
            F = testCase.Findings; P = reshape(testCase.Pages, 1, []);
            hitRows = 0;
            for r = 1:height(F)
                if contains(F.item(r), [">", ":"]), continue; end   % a finding on one block, named by the item as is
                pi = find([P.path] == F.page(r), 1);
                if isempty(pi), continue; end
                bi = find([P(pi).blocks.name] == F.item(r), 1);
                if isempty(bi), continue; end
                base = P; base(pi).blocks(bi).l = base(pi).blocks(bi).l + 10;
                keys = layout_changed(P, base);
                testCase.verifyNotEmpty(keys, "layout_changed named no changed block for " + F.page(r) + " " + F.item(r));
                testCase.verifyTrue(~isempty(layout_gate("moved", F(r, :), keys, layout_gate("read", "", "moved")).unlisted), "the finding on " + F.item(r) + " is not matched by its changed block");
                testCase.verifyFalse(any(~isempty(layout_gate("moved", F, layout_changed(P, P), layout_gate("read", "", "moved")).unlisted)), "nothing changed, nothing may match");
                hitRows = hitRows + 1;
                if hitRows == 3, break; end
            end
            testCase.assertGreaterThan(hitRows, 0, "no finding on a single block to try the matching on");
        end
    end

    methods (Static, Access = private)
        function state = issueState(n)
            [st, out] = system(sprintf('gh issue view %d --json state --jq .state', n));
            state = "UNKNOWN"; if st == 0, state = strtrim(string(out)); end
        end
    end
end
