function [findings, warnings] = layout_lint(source, options)
%LAYOUT_LINT Own layout lint of a Simulink model: reads positions, colours and lines, moves nothing (issue #242).
%   findings = layout_lint("uav_first_flight") opens the model read-only (loads it when it is not loaded, closes it
%   again, changes nothing) and returns a table with the columns page, rule, item, measured and expected: one row per
%   finding of the rules of ADR-0008 that a script can decide (A, I, K, TC, IC, W). Findings named in
%   layout_exemptions are left out. A rule that has no row here has none to measure; see the ADR.
%   findings = layout_lint(pages) lints pages built by layout_extract or layout_item (the tests use this).
%   Options: ImageFolder, the folder of the icon files (default models/images of this repo; "" skips the file test);
%   Exemptions, a table like layout_exemptions(); TagPairs, a table like layout_tag_pairs(): the listed pairs of W6.
%   [findings, warnings] also returns the two warnings of ADR-0008 D4(d), outside the ratchet: L03 (page frame) and
%   L12 (names), same columns.
%   layout_counts(findings) gives the count per page and rule that the ratchet (ADR-0008 D4) compares.
    arguments
        source
        options.ImageFolder (1,1) string = string(fullfile(fileparts(fileparts(mfilename("fullpath"))), "models", "images"))
        options.Exemptions table = layout_exemptions()
        options.TagPairs table = layout_tag_pairs()
    end
    if isstruct(source)
        pages = source;
    else
        pages = layout_extract(source);
    end
    holders = strings(0, 1);   % pages that hold a block with a script: the block of that name is a container, not a function block
    for p = pages(:)'
        if any(arrayfun(@(b) b.code ~= "", p.blocks)), holders(end + 1, 1) = p.path; end %#ok<AGROW>
    end
    rows = cell(0, 5);
    for p = pages(:)'
        parts = {layout_lint_geometry(p), layout_lint_style(p, options.ImageFolder), layout_lint_wiring(p, holders, pages)};
        for k = 1:numel(parts)
            f = parts{k};
            for r = 1:size(f, 1)
                rows(end + 1, :) = {p.path, f{r, 1}, f{r, 2}, f{r, 3}, f{r, 4}}; %#ok<AGROW>
            end
        end
    end
    rows = [rows; modelRules(pages)];
    findings = cell2table(rows, VariableNames=["page", "rule", "item", "measured", "expected"]);
    findings = convertvars(findings, 1:5, "string");
    ex = options.Exemptions;
    key = findings.rule + "|" + findings.page + "|" + findings.item;
    findings = findings(~ismember(key, string(ex.rule) + "|" + string(ex.page) + "|" + string(ex.item)), :);
    listed = findings.rule == "W6" & ismember(findings.page + "|" + findings.item, string(options.TagPairs.page) + "|" + string(options.TagPairs.item));
    findings = findings(~listed, :);
    findings = sortrows(findings, ["page", "rule", "item"]);
    if nargout > 1
        warnings = pageWarnings(pages);
    end
end

function w = pageWarnings(pages)
    rows = cell(0, 5);
    for p = pages(:)'
        B = p.blocks;
        if isempty(B) || p.cls ~= "flow", continue; end
        l = min([[B.l], [p.areas.l]]); r = max([[B.r], [p.areas.r]]);
        t = min([[B.t], [p.areas.t]]); b = max([[B.b], [p.areas.b]]);
        func = B([B.type] == "SubSystem" | [B.type] == "Constant");
        aspect = (r - l) / max(b - t, 1);
        cover = sum(arrayfun(@(x) (x.r - x.l) * (x.b - x.t), func)) / max((r - l) * (b - t), 1);
        if aspect < 1.3 || aspect > 1.9
            rows(end + 1, :) = {p.path, "L03", "page", sprintf("aspect %.2f", aspect), "1.3 to 1.9"}; %#ok<AGROW>
        elseif numel(func) >= 5 && cover < 0.25
            rows(end + 1, :) = {p.path, "L03", "page", sprintf("blocks cover %.2f", cover), "at least 0.25"}; %#ok<AGROW>
        end
        for x = B
            if ~x.showName || ~x.nameBelow
                rows(end + 1, :) = {p.path, "L12", x.name, "name hidden or not below", "shown below the block"}; %#ok<AGROW>
            end
        end
    end
    w = cell2table(rows, VariableNames=["page", "rule", "item", "measured", "expected"]);
    w = convertvars(w, 1:5, "string");
end

function rows = copyMarkers(p)
%COPYMARKERS I10: a shown name (line, port, port label, tag, block) with a copy or delay marker _prev or _g0 to _g3 (ADR-0008, ADR-0006 D78).
    rows = cell(0, 5);
    marker = "(^|_)g[0-3](_|$)|_prev(_|$)";
    seen = strings(0, 1);
    shown = strings(0, 2);   % kind, name
    for b = reshape(p.blocks, 1, [])
        shown = [shown; ["block", b.name]; ["tag", b.tag]]; %#ok<AGROW>
        if isfield(b, "portName"), shown = [shown; ["port", b.portName]]; end %#ok<AGROW>   % bus element ports (release/1.1)
        if b.code == ""   % the labels of a MATLAB Function block are its arguments, which keep their names (Owner, 2026-12-25)
            for n = [reshape(b.inLabels, 1, []), reshape(b.outLabels, 1, [])]
                shown = [shown; ["label", n]]; %#ok<AGROW>
            end
        end
    end
    for L = reshape(p.lines, 1, [])
        shown = [shown; ["line", L.name]]; %#ok<AGROW>
    end
    for k = 1:size(shown, 1)
        n = shown(k, 2);
        if strlength(n) > 0 && ~isempty(regexp(n, marker, "once")) && ~any(seen == shown(k, 1) + "|" + n)
            seen(end + 1, 1) = shown(k, 1) + "|" + n; %#ok<AGROW>
            rows(end + 1, :) = {p.path, "I10", n, shown(k, 1) + " " + n, "no _prev or _g0 to _g3"}; %#ok<AGROW>
        end
    end
end

function rows = modelRules(pages)
%MODELRULES The rules that look at more than one page: I2 (what flight_stack holds, ADR-0008 table).
    rows = cell(0, 5);
    owner = dictionary(["estimator", "flight_sequencer", "land_detector", "takeoff", "mc_pos_control", ...
        "mc_att_control", "mc_rate_control", "control_allocator", "output_stage"], ...
        ["estimator", "mode_and_mission", "mode_and_mission", "position_loop", "position_loop", ...
        "attitude_loop", "rate_loop", "allocation_and_output", "allocation_and_output"]);
    six = ["estimator", "mode_and_mission", "position_loop", "attitude_loop", "rate_loop", "allocation_and_output"];
    for p = pages(:)'
        if isempty(p.blocks), continue; end
        segs = split(p.path, "/");
        names = [p.blocks.name];
        types = [p.blocks.type];
        if numel(segs) >= 2 && segs(end) == "flight_stack"
            subs = names(types == "SubSystem");
            extra = setdiff(subs, six);
            missing = setdiff(six, subs);
            for n = [extra, missing]
                rows(end + 1, :) = {p.path, "I2", n, "flight_stack holds " + strjoin(subs, ","), strjoin(six, ",")}; %#ok<AGROW>
            end
        end
        rows = [rows; copyMarkers(p)];
        inStack = find(segs == "flight_stack", 1);
        if ~isempty(inStack) && numel(segs) > inStack
            home = segs(inStack + 1);
            for n = names(types == "SubSystem")
                if isKey(owner, n) && owner(n) ~= home
                    rows(end + 1, :) = {p.path, "I2", n, "inside " + home, "inside " + owner(n)}; %#ok<AGROW>
                end
            end
        end
    end
end
