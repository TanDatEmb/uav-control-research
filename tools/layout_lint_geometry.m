function F = layout_lint_geometry(p)
%LAYOUT_LINT_GEOMETRY Rules A1 to A11 and A13 of ADR-0008 on one page (issue #242). Called by layout_lint.
%   F is an Nx4 cell array {rule, item, measured, expected}. Item names follow the throwaway prototype of the ADR
%   (a block name, or "producer>consumer"), so the named exemptions of layout_exemptions match.
    F = cell(0, 4);
    B = p.blocks;
    if isempty(B), return; end
    names = [B.name];
    idx = @(n) find(names == n, 1);
    isSub = [B.type] == "SubSystem";
    subs = find(isSub);
    flow = p.cls == "flow";
    function add(rule, item, measured, expected)
        F(end + 1, :) = {rule, string(item), string(measured), string(expected)};
    end
    yc = @(b) (b.t + b.b) / 2;
    % A4 and A7 gaps: the base, or more up to the room a line label needs (ADR-0008 A4, A7; Simulink cannot move a label).
    % maxName is the longest signal name on the lines of the page; the 30 is the piece after a branch point (A5).
    maxName = 0;
    if ~isempty(p.lines), maxName = max([0, strlength([p.lines.name])]); end
    labelRoom = 5 * ceil((5 * maxName + 20) / 5) + 30;
    gapOk = @(g, base) g == base || (g > base && g <= labelRoom);
    function w = labelWant(base)
        w = string(base);
        if labelRoom > base, w = sprintf("%g, or up to %g for a line label", base, labelRoom); end
    end

    % A8: grid of 5 px ---------------------------------------------------------------------------------------
    skip = ["CustomWebBlock", "DashboardScope", "CustomTuningWebBlock", "CustomCallbackButton", "LampBlock", ...
        "DigitalClock", "Constant"];
    for b = B
        if any(b.type == skip), continue; end
        if mod(b.l, 5) || mod(b.r, 5)
            add("A8", b.name, sprintf("l=%g r=%g", b.l, b.r), "multiples of 5");
        elseif b.type == "SubSystem" && (mod(b.t, 5) || mod(b.b, 5))
            add("A8", b.name, sprintf("t=%g b=%g", b.t, b.b), "multiples of 5");
        end
    end
    for a = p.areas
        if any(mod([a.l a.r a.t a.b], 5))
            add("A8", "area " + a.label, sprintf("%g %g %g %g", a.l, a.t, a.r, a.b), "multiples of 5");
        end
    end
    if ~flow, return; end

    % A2: size of a functional block -------------------------------------------------------------------------
    wantW = 380;
    if p.top, wantW = 340; end
    for i = subs
        b = B(i);
        n = max(size(b.ins, 1), size(b.outs, 1));
        if b.r - b.l ~= wantW
            add("A2", b.name + ":w", b.r - b.l, wantW);
        end
    end

    % lines between blocks -----------------------------------------------------------------------------------
    fan = containers.Map("KeyType", "char", "ValueType", "double");
    for L = p.lines
        if L.src ~= ""
            k = char(L.src + "#" + L.sp);
            if isKey(fan, k), fan(k) = fan(k) + 1; else, fan(k) = 1; end
        end
    end
    for L = p.lines
        s = []; e = [];
        if L.fromPort && L.src ~= "", s = idx(L.src); end
        if L.dst ~= "", e = idx(L.dst); end
        if isempty(s) && isempty(e), continue; end
        sb = []; eb = [];
        if ~isempty(s), sb = B(s); end
        if ~isempty(e), eb = B(e); end
        % A3 and A7 on the input side: a tag or a Rate Transition level with the port, 40 px left of the block
        if ~isempty(sb) && ~isempty(eb) && any(eb.type == ["SubSystem", "RateTransition"]) ...
                && any(sb.type == ["Inport", "From", "RateTransition"]) && ~(sb.type == "RateTransition" && eb.type == "RateTransition") ...
                && fan(char(sb.name + "#" + L.sp)) == 1   % a tag with several readers is W4's business
            rule = "A3";
            if sb.type == "RateTransition", rule = "A7"; end
            dy = abs(sb.outs(L.sp, 2) - eb.ins(L.dp, 2));
            if dy > 1
                add(rule, sb.name + ">" + eb.name, sprintf("dy=%g", dy), "level (1 px)");
            elseif rule == "A7" && ~gapOk(eb.l - sb.r, 40)
                add(rule, sb.name + ">" + eb.name, sprintf("gap=%g", eb.l - sb.r), labelWant(40));
            elseif rule == "A3" && eb.l - sb.r ~= 40
                add(rule, sb.name + ">" + eb.name, sprintf("gap=%g", eb.l - sb.r), 40);
            end
        end
        % A6: an output that continues by line is orthogonal with at most 2 bends
        backLine = ~isempty(sb) && L.pts(end, 1) < L.pts(1, 1);
        if ~isempty(sb) && sb.type == "SubSystem"   % the extra bends of a W1 back line are exempt, a slant never is
            if ~isOrthogonal(L.pts)
                add("A6", sb.name + ":slant", "slanted segment", "horizontal or vertical");
            elseif nBends(L.pts) > 2 && ~backLine
                tail = "?"; if ~isempty(eb), tail = eb.name; end
                add("A6", sb.name + ">" + tail + ":bends", nBends(L.pts), "at most 2");
            end
        end
        % A11: a forward line between neighbour functional blocks is straight
        if ~isempty(sb) && ~isempty(eb) && sb.type == "SubSystem" && eb.type == "SubSystem" && eb.l >= sb.r ...
                && eb.t < sb.b && eb.b > sb.t   % neighbours: the rows overlap
            if any(abs(L.pts(:, 2) - L.pts(1, 2)) > 1)
                add("A11", sb.name + ">" + eb.name, sprintf("dy=%g", max(abs(L.pts(:, 2) - L.pts(1, 2)))), "straight (1 px)");
            end
        end
        % A1: neighbours in a chain: left edge right of the previous right edge, equal tops
        if ~isempty(sb) && ~isempty(eb) && sb.type == "SubSystem" && eb.type == "SubSystem" && eb.l > sb.l ...
                && eb.t < sb.b && eb.b > sb.t
            if eb.l < sb.r
                add("A1", sb.name + ">" + eb.name, sprintf("l=%g < r=%g", eb.l, sb.r), "left edge right of the previous block");
            elseif eb.t ~= sb.t
                add("A1", sb.name + ">" + eb.name, sprintf("t=%g vs %g", eb.t, sb.t), "equal tops");
            end
        end
    end

    % A3: the tags that feed one column of blocks share one width, from the widest "[name]" at 6 px per character
    feeds = strings(0, 1); col = zeros(0, 1); fromIdx = zeros(0, 1);
    for L = p.lines
        if L.src ~= "" && L.dst ~= ""
            s = idx(L.src); e = idx(L.dst);
            if B(s).type == "From" && B(e).type == "SubSystem"
                feeds(end + 1, 1) = L.src; col(end + 1, 1) = B(e).l; fromIdx(end + 1, 1) = s; %#ok<AGROW>
            end
        end
    end
    for c = unique(col)'
        members = unique(fromIdx(col == c));
        widest = max(6 * (strlength([B(members).tag]) + 2));
        want = max(90, ceil(widest / 5) * 5 + 30);
        for m = members'
            if B(m).r - B(m).l ~= want
                add("A3", B(m).name + ":width", B(m).r - B(m).l, want);
            end
        end
    end

    % terminal items right of an output (A4, A5, A7, A9, A13) ------------------------------------------------
    terms = find(ismember([B.type], ["Outport", "Goto", "Terminator", "UnitDelay"]));
    levels = cell(numel(B), max([1, arrayfun(@(i) size(B(i).outs, 1), subs)]));   % rows (dy) of the items under each output
    for t = terms
        tb = B(t);
        % the output this item hangs on, by the line into it; a Goto after a Unit Delay hangs on the delay's output
        bi = 0; bk = 0; src = tb.name;
        for hop = 1:2
            into = find(string([p.lines.dst]) == src, 1);
            if isempty(into), break; end
            L1 = p.lines(into);
            if L1.src == "" || isempty(idx(L1.src)), break; end
            if B(idx(L1.src)).type == "SubSystem", bi = idx(L1.src); bk = L1.sp; break; end
            if B(idx(L1.src)).type ~= "UnitDelay" || tb.type ~= "Goto", break; end
            src = L1.src;
        end
        if bi == 0 || isnan(bk) || bk < 1 || bk > size(B(bi).outs, 1), continue; end
        best = yc(tb) - B(bi).outs(bk, 2);
        levels{bi, bk}(end + 1) = round(best);   % a Unit Delay and the Goto after it share one row: one item
        sb = B(bi);
        if ~any(abs(round(best * 10) / 10 - [0 25 50 75]) < 0.05)
            add("A5", tb.name, sprintf("dy=%g", best), "0, 25, 50 or 75");
        end
        d = tb.l - sb.r;
        if best > 1, continue; end   % items stacked under the first sit in the column of the first or of a delay chain
        switch tb.type
            case {"Outport", "Terminator"}
                if ~gapOk(d, 60), add("A4", sb.name + ">" + tb.name, sprintf("gap=%g", d), labelWant(60)); end
            case "UnitDelay"
                if ~gapOk(d, 60), add("A7", sb.name + ">" + tb.name, sprintf("gap=%g", d), labelWant(60)); end
            case "Goto"
                if d ~= 140, add("A13", sb.name + ">" + tb.name, sprintf("gap=%g", d), 140); end
        end
    end
    % A9: pitch of outputs that carry items
    for i = subs
        o = B(i).outs;
        [~, ord] = sort(o(:, 2));
        for q = 1:numel(ord) - 1
            k1 = ord(q); k2 = ord(q + 1);
            need = max(40, 25 * numel(unique(levels{i, k1})));
            if o(k2, 2) - o(k1, 2) < need - 0.01
                add("A9", B(i).name + ":out" + k1, sprintf("pitch=%g", o(k2, 2) - o(k1, 2)), need);
            end
        end
    end

    % A2 height: the floor, plus the extra pitch of every output that carries 2 or 3 items
    for i = subs
        b = B(i);
        n = max(size(b.ins, 1), size(b.outs, 1));
        need = max(80, 40 * n);
        for k = 1:size(b.outs, 1)
            need = need + max(0, 25 * numel(unique(levels{i, k})) - 40);
        end
        if b.b - b.t < need
            add("A2", b.name + ":h", b.b - b.t, need);
        end
    end

    % A1: every row of the page starts at one left column (the leftmost head)
    order = subs(:)';
    [~, o] = sort([B(order).t]); order = order(o);
    rowHeads = zeros(1, 0); rowTop = []; rowBot = []; rowL = [];
    for i = order
        hit = find(B(i).t < rowBot & B(i).b > rowTop, 1);
        if isempty(hit)
            rowTop(end + 1) = B(i).t; rowBot(end + 1) = B(i).b; rowL(end + 1) = B(i).l; rowHeads(end + 1) = i; %#ok<AGROW>
        else
            rowTop(hit) = min(rowTop(hit), B(i).t); rowBot(hit) = max(rowBot(hit), B(i).b);
            if B(i).l < rowL(hit), rowL(hit) = B(i).l; rowHeads(hit) = i; end
        end
    end
    for q = 1:numel(rowHeads)
        if rowL(q) ~= min(rowL)
            add("A1", B(rowHeads(q)).name + ":column", sprintf("l=%g", rowL(q)), sprintf("l=%g", min(rowL)));
        end
    end

    % A14: two signal lines of different outputs do not cross
    for a = 1:numel(p.lines)
        for c = a + 1:numel(p.lines)
            La = p.lines(a); Lc = p.lines(c);
            if La.src == Lc.src && La.sp == Lc.sp, continue; end
            if crosses(La.pts, Lc.pts)
                add("A14", La.src + ">" + La.dst + " x " + Lc.src + ">" + Lc.dst, "cross", "no crossing");
            end
        end
    end

    % A10: blocks of one column share a left edge
    for a = 1:numel(subs)
        for c = 1:numel(subs)
            ba = B(subs(a)); bc = B(subs(c));
            if ba.name < bc.name && abs(ba.l - bc.l) > 0 && abs(ba.l - bc.l) < 20
                add("A10", ba.name + "|" + bc.name, sprintf("dl=%g", abs(ba.l - bc.l)), "equal left edge");
            end
        end
    end
end

function tf = isOrthogonal(pts)
    tf = all(pts(1:end-1, 1) == pts(2:end, 1) | pts(1:end-1, 2) == pts(2:end, 2));
end

function n = nBends(pts)
    n = 0;
    for k = 1:size(pts, 1) - 2
        a = pts(k, :); m = pts(k + 1, :); z = pts(k + 2, :);
        if (a(1) == m(1)) ~= (m(1) == z(1)) || (a(2) == m(2)) ~= (m(2) == z(2))
            n = n + 1;
        end
    end
end

function tf = crosses(p, q)
%CROSSES True when a segment of p meets a segment of q in the inside of both (an orthogonal crossing).
    tf = false;
    for i = 1:size(p, 1) - 1
        for j = 1:size(q, 1) - 1
            a = p(i:i+1, :); c = q(j:j+1, :);
            if a(1, 2) == a(2, 2) && c(1, 1) == c(2, 1)       % a horizontal, c vertical
                tf = inside(a(:, 1), c(1, 1)) && inside(c(:, 2), a(1, 2));
            elseif a(1, 1) == a(2, 1) && c(1, 2) == c(2, 2)   % a vertical, c horizontal
                tf = inside(a(:, 2), c(1, 2)) && inside(c(:, 1), a(1, 1));
            end
            if tf, return; end
        end
    end
end

function tf = inside(range, v)
    tf = v > min(range) && v < max(range);
end
