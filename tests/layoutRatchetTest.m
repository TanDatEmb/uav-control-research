classdef layoutRatchetTest < matlab.unittest.TestCase
%LAYOUTRATCHETTEST The own layout lint of the model never gets worse (ADR-0008 D4, issue #242).
%   (a) per page and rule the finding count stays at or under tests/baselines/layout_lint.csv;
%   (b) a block that is new or changed against the base ref has no finding of its own.
%   Base ref: environment UCR_RATCHET_BASE, default origin/main; set it to the target branch of a PR into release/X.Y. L03 and L12 are warnings, not gated.
%   Fails where models/uav_first_flight.slx is absent.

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
            testCase.assertTrue(isfile(file), "models/uav_first_flight.slx is missing");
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
            testCase.verifyEmpty(rose, "findings above the baseline, a group of pages: an old page and the pages joined with it by layout_pages.csv, together (group, rule, count, allowed):" + newline + ...
                strjoin(rose.group + " " + rose.rule + " " + string(rose.count) + " > " + string(rose.allowed), newline));
        end

        function everyListedTagPairIsInTheModel(testCase)
            % A row of tools/layout_tag_pairs.m without its pair would let the pair come back unseen.
            list = layout_tag_pairs();
            all = layout_lint(testCase.Pages, ImageFolder=fullfile(testCase.Root, "models", "images"), TagPairs=list([], :));
            all = all(all.rule == "W6", :);
            testCase.verifyEqual(numel(unique(list.page + "|" + list.item)), height(list), "a row is there twice");
            testCase.verifyEmpty(setdiff(list.page + "|" + list.item, all.page + "|" + all.item), "listed pairs that the model does not have: remove the rows");
        end

        function newOrChangedBlocksAreClean(testCase)
            ref = string(getenv("UCR_RATCHET_BASE"));
            if ref == "", ref = "origin/main"; end
            [st, base] = system(sprintf('git --no-pager -C "%s" merge-base -- "%s" HEAD', testCase.Root, ref));
            testCase.assertEqual(st, 0, "cannot find the base " + ref + ": " + string(base));
            base = strtrim(string(base));
            tmp = string(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder);
            file = fullfile(tmp, "uav_first_flight.slx");
            [st, msg] = system(sprintf('git --no-pager -C "%s" show "%s:models/uav_first_flight.slx" > "%s"', testCase.Root, base, file));
            testCase.assertEqual(st, 0, "cannot read models/uav_first_flight.slx at " + base + ": " + string(msg));
            keys = layout_changed(testCase.Pages, layout_extract(file));
            list = layout_gate("read", fullfile(testCase.Root, "tests", "baselines", "layout_moved.csv"), "moved");
            m = layout_gate("moved", testCase.Findings, keys, list);
            bad = m.unlisted;
            testCase.verifyEmpty(bad, "findings on blocks that are new or moved against " + ref + " (merge base " + base + ") and not on tests/baselines/layout_moved.csv:" + newline + strjoin(bad.page + " " + bad.rule + " " + bad.item, newline));
            testCase.verifyEmpty(m.stale, "entries of tests/baselines/layout_moved.csv without a finding any more: remove them (the list may only shrink):" + newline + strjoin(m.stale.page + " " + m.stale.item + " " + m.stale.rule + " #" + m.stale.issue, newline));
        end

        function theListOnlyShrinks(testCase)
            ref = string(getenv("UCR_RATCHET_BASE"));
            if ref == "", ref = "origin/main"; end
            [st, base] = system(sprintf('git --no-pager -C "%s" merge-base -- "%s" HEAD', testCase.Root, ref));
            testCase.assertEqual(st, 0, "cannot find the base " + ref + ": " + string(base));
            base = strtrim(string(base));
            tmp = string(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder);
            old = struct("moved", layout_gate("empty", "moved"), "pages", layout_gate("empty", "pages"));
            for which = ["moved", "pages"]
                name = "layout_" + which + ".csv";
                file = fullfile(tmp, name);
                [st, listed] = system(sprintf('git --no-pager -C "%s" ls-tree --name-only "%s" -- "tests/baselines/%s"', testCase.Root, base, name));
                testCase.assertEqual(st, 0, "git ls-tree failed: " + string(listed));
                if strlength(strtrim(string(listed))) > 0
                    [st, text] = system(sprintf('git --no-pager -C "%s" show "%s:tests/baselines/%s"', testCase.Root, base, name));
                    testCase.assertEqual(st, 0, "git show failed: " + string(text));
                    writelines(string(text), file);
                    old.(which) = layout_gate("read", file, which);
                end
            end
            cur = struct("moved", layout_gate("read", fullfile(testCase.Root, "tests", "baselines", "layout_moved.csv"), "moved"), ...
                "pages", layout_gate("read", fullfile(testCase.Root, "tests", "baselines", "layout_pages.csv"), "pages"));
            added = layout_gate("added", cur.moved, old.moved);
            bad = layout_gate("unbacked", added, cur.pages, old.pages);
            if ~isempty(bad)   % the base model says which of these rows only carry a finding it already had
                file = fullfile(tmp, "uav_first_flight.slx");
                [st, msg] = system(sprintf('git --no-pager -C "%s" show "%s:models/uav_first_flight.slx" > "%s"', testCase.Root, base, file));
                testCase.assertEqual(st, 0, "cannot read models/uav_first_flight.slx at " + base + ": " + string(msg));
                baseFindings = layout_lint(layout_extract(file), ImageFolder=fullfile(testCase.Root, "models", "images"));
                bad = layout_gate("unbacked", added, cur.pages, old.pages, baseFindings);
            end
            testCase.verifyEmpty(bad, "rows added to tests/baselines/layout_moved.csv whose page is not a new page, or an origin of one, in layout_pages.csv of the same PR, and whose finding the base model does not have (the list may only shrink):" + newline + strjoin(bad.page + " " + bad.item + " " + bad.rule + " #" + bad.issue, newline));
        end

        function everyListedFindingHasAnOpenOwningIssue(testCase)
            list = layout_gate("read", fullfile(testCase.Root, "tests", "baselines", "layout_moved.csv"), "moved");
            if isempty(list), return; end
            [st, ~] = system("gh --version");
            testCase.assertEqual(st, 0, "gh is needed to see whether the owning issues are open");
            bad = layout_gate("issues", list, @(n) layoutRatchetTest.issueState(n));
            testCase.verifyEmpty(bad, "entries of tests/baselines/layout_moved.csv whose owning issue is not open:" + newline + strjoin(bad.page + " " + bad.item + " " + bad.rule + " #" + bad.issue, newline));
        end

        function theIssueAnswerOfGhIsParsed(testCase)
            testCase.verifyEqual(layoutRatchetTest.parseIssue('{"state":"OPEN","url":"https://github.com/o/r/issues/5"}'), "OPEN");
            testCase.verifyEqual(layoutRatchetTest.parseIssue('{"state":"CLOSED","url":"https://github.com/o/r/issues/5"}'), "CLOSED");
            testCase.verifyEqual(layoutRatchetTest.parseIssue('{"state":"OPEN","url":"https://github.com/o/r/pull/5"}'), "PULL REQUEST");
        end

        function anAnswerThatIsNotTheIssueIsAnError(testCase)
            for bad = ["", "no issue found", "{""state"":""OPEN""}", "[1, 2]", "{""state"":null,""url"":null}", "[{""state"":""OPEN"",""url"":""u""},{""state"":""OPEN"",""url"":""u""}]"]
                testCase.verifyError(@() layoutRatchetTest.parseIssue(char(bad)), "layoutRatchetTest:gh");
            end
        end

        function aFindingOnAChangedBlockIsFound(testCase)
            % end to end: change one block in a copy of the pages, layout_changed names it, and the matching marks its finding
            % The findings are those without the exemption list: the model itself has none left to try the matching on.
            ex = layout_exemptions(); P = reshape(testCase.Pages, 1, []);
            F = layout_lint(testCase.Pages, ImageFolder=fullfile(testCase.Root, "models", "images"), Exemptions=ex([], :));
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
                testCase.verifyTrue(~isempty(layout_gate("moved", F(r, :), keys, layout_gate("empty", "moved")).unlisted), "the finding on " + F.item(r) + " is not matched by its changed block");
                testCase.verifyEmpty(layout_gate("moved", F, layout_changed(P, P), layout_gate("empty", "moved")).unlisted, "nothing changed, nothing may match");
                hitRows = hitRows + 1;
                if hitRows == 3, break; end
            end
            testCase.assertGreaterThan(hitRows, 0, "no finding on a single block to try the matching on");
        end
    end

    methods (Static, Access = {?layoutRatchetTest})
        function state = issueState(n)
            [st, out] = system(sprintf('cd "%s" && gh issue view %d --json state,url 2>&1 < /dev/null | cat', fileparts(fileparts(mfilename("fullpath"))), n));
            assert(st == 0, "gh could not read issue %d: %s", n, strtrim(out));   % the pipe hides gh's own status: parseIssue fails on any other answer
            state = layoutRatchetTest.parseIssue(out);
        end

        function state = parseIssue(json)
            try
                info = jsondecode(char(json));
                assert(isstruct(info) && isscalar(info) && isfield(info, "state") && isfield(info, "url") ...
                    && ischar(info.state) && ~isempty(info.state) && ischar(info.url) && ~isempty(info.url));
            catch
                error("layoutRatchetTest:gh", "gh did not answer with the state and url of the issue: %s", strtrim(string(json)));
            end
            state = string(info.state);
            if contains(string(info.url), "/pull/"), state = "PULL REQUEST"; end
        end
    end
end
