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
            testCase.assertTrue(all(isfinite(base.count) & base.count >= 0 & base.count == round(base.count)), "baseline counts must be whole numbers");
            testCase.assertEqual(numel(unique(base.page + "|" + base.rule)), height(base), "baseline has a repeated (page, rule)");
            cur = layout_counts(testCase.Findings);
            key = @(t) t.page + "|" + t.rule;
            [~, ia, ib] = intersect(key(cur), key(base));
            allowed = zeros(height(cur), 1);
            allowed(ia) = base.count(ib);
            rose = cur(cur.count > allowed, :);
            testCase.verifyEmpty(rose, "findings above the baseline (page, rule, count):" + newline + strjoin(rose.page + " " + rose.rule + " " + string(rose.count), newline));
        end

        function newOrChangedBlocksAreClean(testCase)
            ref = string(getenv("UCR_RATCHET_BASE"));
            if ref == "", ref = "origin/release/simulink-v1"; end
            [st, base] = system(sprintf('git -C "%s" merge-base "%s" HEAD', testCase.Root, ref));
            testCase.assertEqual(st, 0, "cannot find the base " + ref + ": " + string(base));
            base = strtrim(string(base));
            tmp = string(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder);
            file = fullfile(tmp, "uav_first_flight.slx");
            [st, msg] = system(sprintf('git -C "%s" show "%s:models/uav_first_flight.slx" > "%s"', testCase.Root, base, file));
            testCase.assertEqual(st, 0, "cannot read models/uav_first_flight.slx at " + base + ": " + string(msg));
            keys = layout_changed(testCase.Pages, layout_extract(file));
            hit = layoutRatchetTest.onKeys(testCase.Findings, keys);
            testCase.verifyEmpty(testCase.Findings(hit, :), "findings on blocks that are new or changed against " + ref + " (merge base " + base + ")");
        end

        function aFindingOnAChangedBlockIsFound(testCase)
            % the matching of newOrChangedBlocksAreClean must see a finding on a key it is given, whatever the item form
            F = testCase.Findings;
            testCase.assertNotEmpty(F, "the release file has no finding to match");
            for r = [1, height(F)]
                names = split(F.item(r), [">", ":"]);
                keys = F.page(r) + "|" + names(1);
                testCase.verifyTrue(layoutRatchetTest.onKeys(F(r, :), keys), "no match for " + F.page(r) + " " + F.item(r));
            end
            testCase.verifyFalse(any(layoutRatchetTest.onKeys(F, strings(0, 1))), "an empty key set must match nothing");
        end
    end

    methods (Static, Access = private)
        function hit = onKeys(F, keys)
            hit = false(height(F), 1);
            for r = 1:height(F)
                names = split(F.item(r), [">", ":"]);
                hit(r) = any(ismember(F.page(r) + "|" + names, keys));
            end
        end
    end
end
