function F = layout_lint_style(p, imageFolder)
%LAYOUT_LINT_STYLE Rules K1 to K5 (fills and borders), TC (tags) and IC (icons) of ADR-0008 on one page (issue #242).
%   F is an Nx4 cell array {rule, item, measured, expected}. Called by layout_lint.
    F = cell(0, 4);
    B = p.blocks;
    cls = p.cls;
    function add(rule, item, measured, expected)
        F(end + 1, :) = {rule, string(item), string(measured), string(expected)};
    end
    near = @(a, b) ~isempty(a) && ~isempty(b) && all(abs(a - b) <= 1 / 255 + 1e-9);
    white = @(c) isempty(c) || all(c >= 254 / 255);
    red = layout_roles("hex", "#C0504D");
    routing = ["Inport", "Outport", "RateTransition", "UnitDelay", "Terminator"];
    for b = B
        isFunc = any(b.type == ["SubSystem", "Constant", "DigitalClock"]);
        % K5 no white subsystem, K1 role fill
        if b.type == "SubSystem" && white(b.fill) && cls ~= "dashboard"
            add("K5", b.name, "white", "role fill");
        elseif isFunc && ~white(b.fill)
            want = layout_roles("block", p.path, b.name);
            if ~near(b.fill, want)
                add("K1", b.name, hexOf(b.fill), hexOf(want));
            end
        end
        if cls ~= "flow", continue; end
        % K3 routing blocks are white
        % the 10 x 10 dot of a bus element port is black on the approved drawings (A4); only the numbered 30 x 14 port is white
        isDot = any(b.type == ["Inport", "Outport"]) && b.r - b.l <= 10.5 && b.b - b.t <= 10.5;
        if any(b.type == routing) && ~white(b.fill) && ~isDot
            add("K3", b.name, hexOf(b.fill), "white");
        end
        % K4 the red border belongs to truth_publisher and estimator only
        isRed = near(b.border, red);
        allowed = any(b.name == ["truth_publisher", "estimator"]) && b.type == "SubSystem";
        truthTag = any(b.type == ["Goto", "From"]) && b.tag ~= "" && layout_signals(b.tag) == "truth";
        if isRed && ~allowed && ~truthTag
            add("K4", b.name, "red border", "none");
        elseif ~isRed && allowed
            add("K4", b.name, hexOf(b.border), "#C0504D");
        end
        % TC tag fill by signal class
        if any(b.type == ["Goto", "From"])
            [class, ~] = layout_signals(b.tag);
            if class == ""
                add("TC", b.name, b.tag, "a name of tools/layout_signals.m");
            else
                want = layout_roles("tag", class);
                if ~near(b.fill, want) && ~(class == "truth" && white(b.fill))
                    add("TC", b.name, hexOf(b.fill), hexOf(want));
                elseif class == "truth" && ~near(b.border, red)
                    add("TC", b.name, "border " + hexOf(b.border), "#C0504D");
                end
            end
        end
    end
    % K2 areas: label and fill by rate group; the "Used by several blocks" box is exempt (W4). The areas of the top page
    % group by role (Flight software, Observe, ...), not by rate: the approved drawing wins (ADR-0008 D6).
    if cls == "flow" && ~p.top
        for a = p.areas
            if contains(a.label, "Used by several blocks"), continue; end
            tok = regexp(a.label, "^.+  ·  (\d+(?:\.\d+)?) Hz  ·  (\d+(?:\.\d+)?) ms$", "tokens", "once");
            if isempty(tok) || abs(str2double(tok{1}) * str2double(tok{2}) - 1000) > 1e-6
                add("K2", a.label, a.label, "Name  ·  <f> Hz  ·  <dt> ms");
            else
                want = layout_roles("rate", str2double(tok{2}));
                if ~near(a.fill, want)
                    add("K2", a.label, hexOf(a.fill), hexOf(want));
                end
            end
        end
    end
    % IC icons of functional blocks (not on dashboards)
    if cls ~= "dashboard"
        for b = B
            if b.type ~= "SubSystem", continue; end
            if b.icon == ""
                add("IC", b.name, "no image(...)", "an icon of models/images");
                continue
            end
            if imageFolder ~= "" && ~isfile(fullfile(imageFolder, b.icon))
                add("IC", b.name, "missing " + b.icon, "file in models/images");
                continue
            end
            if isempty(b.iconBox) || cls ~= "flow", continue; end
            W = b.r - b.l; H = b.b - b.t;
            wIn = 4.3 * max([0, strlength(b.inLabels)']);
            wOut = 4.3 * max([0, strlength(b.outLabels)']);
            lo = wIn + 12; hi = W - wOut - 12;
            x0 = b.iconBox(1) * W; x1 = (b.iconBox(1) + b.iconBox(3)) * W;
            if b.iconBox(4) > 0.6 + 1e-9 || b.iconBox(4) * H > 90 + 1e-9
                add("IC", b.name, sprintf("%.0f px high", b.iconBox(4) * H), "at most 0.6 of the block and 90 px");
            elseif x0 < lo - 1 || x1 > hi + 1
                add("IC", b.name, sprintf("x %.0f..%.0f", x0, x1), sprintf("inside %.0f..%.0f", lo, hi));
            elseif abs((x0 + x1) / 2 - (lo + hi) / 2) > 3
                add("IC", b.name, sprintf("centre %.0f", (x0 + x1) / 2), sprintf("%.0f", (lo + hi) / 2));
            end
        end
    end
end

function s = hexOf(c)
    if isempty(c), s = "unset"; return; end
    s = "#" + upper(string(reshape(dec2hex(round(c * 255), 2)', 1, [])));
end
