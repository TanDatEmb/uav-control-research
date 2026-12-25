classdef layoutRatchetTest < matlab.unittest.TestCase
%LAYOUTRATCHETTEST The own layout lint of the frozen model never gets worse (ADR-0008 D4, issue #242).
%   (a) per page and rule the finding count stays at or under tests/baselines/layout_lint.csv;
%   (b) a block that is new or changed against the base ref has no finding of its own.
%   Base ref: environment UCR_RATCHET_BASE, default origin/release/simulink-v1. L03 and L12 are warnings, not gated.
%   Runs only where models/uav_first_flight.slx exists (release/simulink-v1).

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
            testCase.Pages = layout_extract(file);
            testCase.Findings = layout_lint(testCase.Pages, ImageFolder=fullfile(testCase.Root, "models", "images"));
            testCase.assertGreaterThan(numel([testCase.Pages.lines]), 0, "the extract read no line: the lint would prove nothing");
        end
    end

    methods (Test)
        function countsStayUnderTheBaseline(testCase)
            base = readtable(fullfile(testCase.Root, "tests", "baselines", "layout_lint.csv"), TextType="string");
            cur = layout_counts(testCase.Findings);
            key = @(t) t.page + "|" + t.rule;
            [~, ia, ib] = intersect(key(cur), key(base));
            allowed = zeros(height(cur), 1);
            allowed(ia) = base.count(ib);
            rose = cur(cur.count > allowed, :);
            testCase.verifyEmpty(rose, "findings above the baseline (page, rule, count):" + newline + strjoin(rose.page + " " + rose.rule + " " + string(rose.count), newline));
        end

        function areaLabelsUseTheRatesOfTheModel(testCase)
            % ADR-0008 K2: the label of an area shows the rate that canvas_values.m shows (dt0..dt3 of the model workspace).
            model = "uav_first_flight";
            wasLoaded = bdIsLoaded(model);
            load_system(fullfile(testCase.Root, "models", "uav_first_flight.slx"));
            if ~wasLoaded, cleanup = onCleanup(@() close_system(model, 0)); end %#ok<NASGU>
            p = get_param(model, "ModelWorkspace").getVariable("p");
            dtMs = 1000 * [p.dt0 p.dt1 p.dt2 p.dt3];
            bad = strings(0, 1);
            for pg = testCase.Pages
                if pg.cls ~= "flow" || pg.top, continue; end
                for a = pg.areas
                    tok = regexp(a.label, "^.+  ·  (\d+(?:\.\d+)?) Hz  ·  (\d+(?:\.\d+)?) ms$", "tokens", "once");
                    if isempty(tok), continue; end   % a label of another form is a K2 finding, counted above
                    if ~any(abs(dtMs - str2double(tok{2})) < 1e-6), bad(end + 1, 1) = pg.path + ": " + a.label; end %#ok<AGROW>
                end
            end
            testCase.verifyEmpty(bad, "area labels with a rate the model does not have (dt in ms: " + strjoin(string(dtMs), ", ") + "):" + newline + strjoin(bad, newline));
        end

        function newOrChangedBlocksAreClean(testCase)
            ref = string(getenv("UCR_RATCHET_BASE"));
            if ref == "", ref = "origin/release/simulink-v1"; end
            tmp = string(testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder);
            file = fullfile(tmp, "uav_first_flight.slx");
            [st, ~] = system(sprintf('git -C "%s" show %s:models/uav_first_flight.slx > "%s"', testCase.Root, ref, file));
            testCase.assertEqual(st, 0, "cannot read models/uav_first_flight.slx at " + ref);
            keys = layout_changed(testCase.Pages, layout_extract(file));
            F = testCase.Findings;
            hit = false(height(F), 1);
            for r = 1:height(F)
                names = split(F.item(r), [">", ":"]);
                hit(r) = any(ismember(F.page(r) + "|" + names, keys));
            end
            testCase.verifyEmpty(F(hit, :), "findings on blocks that are new or changed against " + ref);
        end
    end
end
