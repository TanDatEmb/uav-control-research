function F = layout_lint_wiring(p, holders, pages)
%LAYOUT_LINT_WIRING Rules W1 to W6 and I1, I3 to I8 of ADR-0008 on one page (issue #242). Called by layout_lint.
%   F is an Nx4 cell array {rule, item, measured, expected}. I2 needs every page and lives in layout_lint.
%   A path counts as a line between two blocks when it runs through Unit Delay, Delay or Rate Transition blocks
%   only; Goto and From pairs of one tag are the tag path (ADR-0008 "Line, tag or dot").
    if nargin < 2, holders = strings(0, 1); end
    if nargin < 3, pages = p; end
    F = cell(0, 4);
    B = p.blocks;
    if isempty(B) || p.cls ~= "flow", return; end
    function add(rule, item, measured, expected)
        F(end + 1, :) = {rule, string(item), string(measured), string(expected)};
    end
    names = [B.name];
    types = [B.type];
    byName = @(n) B(find(names == n, 1));
    delays = ["UnitDelay", "Delay", "Memory"];
    carry = [delays, "RateTransition"];
    isSub = @(n) n ~= "" && byName(n).type == "SubSystem";

    % boxes that hold the W4 pattern: blocks inside are exempt from W3
    inBox = false(1, numel(B));
    for a = p.areas
        if contains(a.label, "Used by several blocks")
            for k = 1:numel(B)
                cx = (B(k).l + B(k).r) / 2; cy = (B(k).t + B(k).b) / 2;
                inBox(k) = inBox(k) || (cx >= a.l && cx <= a.r && cy >= a.t && cy <= a.b);
            end
        end
    end

    % edges between functional blocks: {from, to, viaTag, signal, line index}
    E = cell(0, 6);
    for i = find(types == "SubSystem")
        for k = 1:size(B(i).outs, 1)
            sinks = trace(B(i).name, k);
            for s = 1:size(sinks, 1)
                if sinks{s, 1} ~= "" && isSub(sinks{s, 1})
                    sig = "";
                    if k <= numel(B(i).outLabels), sig = B(i).outLabels(k); end
                    if sinks{s, 3}, sig = sinks{s, 4}; end
                    E(end + 1, :) = {B(i).name, sinks{s, 1}, sinks{s, 3}, sig, sinks{s, 5}, sinks{s, 6}}; %#ok<AGROW>
                end
            end
        end
    end

    % neighbours: the next functional block to the right whose rows overlap
    sub = find(types == "SubSystem");
    nextOf = strings(1, numel(B));   % names of the nearest column to the right, joined with "|"
    for i = sub
        best = Inf;
        for j = sub
            if j ~= i && B(j).l >= B(i).r && B(j).t < B(i).b && B(j).b > B(i).t && B(j).l < best, best = B(j).l; end
        end
        who = strings(1, 0);
        for j = sub
            if j ~= i && B(j).l == best && B(j).t < B(i).b && B(j).b > B(i).t, who(end + 1) = B(j).name; end %#ok<AGROW>
        end
        nextOf(i) = strjoin(who, "|");
    end
    nextName = containers.Map(cellstr(names), cellstr(nextOf));
    follows = @(x, y) any(split(string(nextName(char(x))), "|") == y);   % y is a right-hand neighbour of x
    isNeighbour = @(x, y) follows(x, y) || follows(y, x);

    % W1, W2, W6
    pairs = unique(string(E(:, 1)) + ">" + string(E(:, 2)));
    for q = pairs'
        parts = split(q, ">");
        x = parts(1); y = parts(2);
        sel = string(E(:, 1)) == x & string(E(:, 2)) == y;
        viaLine = any(~[E{sel, 3}]);
        viaTagOnly = ~viaLine;
        sigs = strjoin(unique(string(E(sel, 4)))', ";");
        if x ~= y && isNeighbour(x, y)
            if viaTagOnly
                add("W1", q, "tags only: " + sigs, "at least one line");
            elseif follows(y, x)
                lows = [E{sel & ~[E{:, 3}]', 6}];
                row = rowBottom(B, byName(x), byName(y));
                for low = lows
                    if low <= row
                        add("W1", q + ":back", sprintf("lowest y=%g", low), sprintf("below %g", row));
                    end
                end
            end
        else
            if viaLine
                add("W2", q, "line", "tag");
            elseif viaTagOnly
                add("W6", q, sigs, "listed pair");
            end
        end
    end
    % W3, W4 and I8 on the ports of the page
    for i = 1:numel(B)
        b = B(i);
        if b.type == "Outport"
            src = lineInto(b.name);
            if ~isempty(src) && src.src ~= "" && byName(src.src).type == "From" && ~inBox(i)
                add("W3", b.name, "driven by a From", "a block output");
            end
            if isempty(src)
                add("I8", b.name, "no input", "a signal made on this page");
            end
        elseif b.type == "Inport"
            sinks = trace(b.name, 1);
            direct = directSubs(sinks);
            for s = 1:size(sinks, 1)
                if sinks{s, 1} ~= "" && byName(sinks{s, 1}).type == "Goto" && ~inBox(i)
                    add("W3", b.name, "feeds a Goto", "a block input");
                end
            end
            if numel(direct) >= 2
                add("W4", b.name, numel(direct) + " readers by line", "Goto in the box, readers use From");
            end
            if isempty(sinks) || all(arrayfun(@(n) n == "" || byName(n).type == "Terminator", string(sinks(:, 1))))
                add("I8", b.name, "read by nothing", "read by a block of this page");
            end
        elseif b.type == "From"
            if ~any(types == "Goto" & [B.tag] == b.tag)
                add("I8", b.name, "tag " + b.tag + " has no Goto", "a Goto of the tag on this page");
            end
        end
    end

    % W5: delay placement and the loop test
    for i = find(ismember(types, carry))
        b = B(i);
        into = lineInto(b.name);
        sinks = trace(b.name, 1);
        fromSub = ~isempty(into) && into.src ~= "" && chainStartsAtSub(b.name);
        users = consumers(sinks);
        toSub = ~isempty(users) && all(arrayfun(@(n) isSub(n), users));
        directSub = ~isempty(sinks) && ~any([sinks{:, 3}]) && all(arrayfun(@(n) n ~= "" && isSub(n), string(sinks(:, 1))));   % no tag, no Goto in between
        if any(b.type == delays)
            if ~(fromSub && toSub) && ~tagFedBeforeItsReader(into, toSub && directSub)
                add("W5", b.name, "producer or consumer not a peer here", "on the line between peers");
            end
        elseif b.type == "RateTransition" && ~inBox(i)
            if ~directSub
                add("W5", b.name, "does not sit at a consumer input", "at the consumer input");
            end
        end
    end
    breakers = "UnitDelay";   % only a Unit Delay breaks a loop; a Rate Transition does not (coordinator, 2026-12-24)
    from = strings(0, 1); to = strings(0, 1);
    for L = p.lines
        if L.src ~= "" && L.dst ~= ""
            from(end + 1) = L.src; to(end + 1) = L.dst; %#ok<AGROW>
        end
    end
    for g = find(types == "Goto")
        for f = find(types == "From" & [B.tag] == B(g).tag)
            from(end + 1) = B(g).name; to(end + 1) = B(f).name; %#ok<AGROW>
        end
    end
    keep = ~ismember(types, breakers);
    if isfield(p, "top") && p.top   % the top page shows no delay: a subsystem with a Unit Delay at one of its ports breaks the loop (Owner, 2026-12-25)
        keep = keep & ~(types == "SubSystem" & arrayfun(@(n) delayAtItsPort(pages, p.path, n), names));
    end
    live = names(keep);
    sel = ismember(from, live) & ismember(to, live);
    if any(sel)
        G = digraph(cellstr(from(sel)), cellstr(to(sel)));
        bins = conncomp(G, "Type", "strong");
        for c = unique(bins)
            members = string(G.Nodes.Name(bins == c))';
            selfLoop = numel(members) == 1 && any(from(sel) == members & to(sel) == members);
            if numel(members) > 1 || selfLoop
                add("W5", strjoin(sort(members), ","), "cycle without a delay", "a delay in every cycle");
            end
        end
    end

    % I1: no data store, local Goto, one name for the signal on port, line and tag
    for b = B
        if any(b.type == ["DataStoreMemory", "DataStoreRead", "DataStoreWrite"])
            add("I1", b.name, b.type, "signals cross borders through ports");
        elseif b.type == "Goto" && b.tagVis ~= "local"
            add("I1", b.name, "scope " + b.tagVis, "local");
        end
    end
    for L = p.lines
        if L.name == "" || L.src == "" && L.dst == "", continue; end
        if L.src ~= "" && byName(L.src).type == "Inport" && portSignal(byName(L.src)) ~= L.name
            add("I1", L.src, "port " + L.src + " signal " + L.name, "one name");
        elseif L.dst ~= "" && byName(L.dst).type == "Outport" && portSignal(byName(L.dst)) ~= L.name
            add("I1", L.dst, "port " + L.dst + " signal " + L.name, "one name");
        elseif L.dst ~= "" && byName(L.dst).type == "Goto" && byName(L.dst).tag ~= L.name
            add("I1", L.dst, "tag " + byName(L.dst).tag + " signal " + L.name, "one name");
        end
    end

    % I3: order of ports of a subsystem by group, on the flight software pages
    if contains(p.path, "/flight_stack")
        for i = sub
            for side = ["in", "out"]
                labels = B(i).inLabels;
                if side == "out", labels = B(i).outLabels; end
                groups = zeros(numel(labels), 1);
                for q = 1:numel(labels)
                    [~, g] = layout_signals(labels(q));
                    if isnan(g)
                        add("I3", B(i).name + ":" + labels(q), "not in tools/layout_signals.m", "a listed signal");
                        g = 0;
                    elseif side == "in" && fedByDelay(pages, p.path, B(i).name, q, 0)
                        g = 8;   % a previous-step value is the input that a Unit Delay feeds, whatever the name says (ADR-0008 I3)
                    end
                    groups(q) = g;
                end
                known = groups > 0;
                if any(diff(groups(known)) < 0)
                    add("I3", B(i).name + ":" + side, strjoin(string(groups(known))', " "), "groups in ascending order");
                end
            end
        end
    end

    % I4 to I7 on the text a block reads
    % A block whose own page holds a block with a script is a container (ADR-0008 I2): it reads nothing itself; the function block inside does.
    for b = B
        if b.type == "SubSystem" && any(holders == p.path + "/" + b.name), b.code = ""; end
        if isempty(regexp(p.path, "^[^/]+/scenario(/|$)", "once")) && ~isempty(regexp(b.code + " " + b.value, ...
                "(?<![\w.])(k\.(wind_white_noise|wrench_events|external_wrench)|p\.mass_properties)\>", "once"))
            add("I4", b.name, "reads the wind noise, a wrench or the true mass", "a signal from scenario");
        end
        if b.code ~= "" && ~isempty(regexp(bodyOf(b.code), "[(,]\s*(p|k)\s*[,)]", "once"))
            add("I5", b.name, "passes p or k whole", "a field such as k.gains");
        end
        if b.type == "SubSystem" && b.code ~= ""
            fields = unique(string(regexp(b.code, "\<[kp]\.[A-Za-z]\w*", "match")));
            want = strjoin(fields, " · ");
            if contains(b.code, "persistent")
                if want == "", want = "state"; else, want = want + " · state"; end
            end
            if b.footer ~= want
                add("I6", b.name, "footer '" + b.footer + "'", "'" + want + "'");
            end
        end
        if b.type == "Constant"
            v = strtrim(b.value);
            if ~isnan(str2double(v)) || ~isvarname(strrep(v, ".", "_"))
                add("I7", b.name, "value " + v, "a workspace name");
            else
                last = regexp(v, "[^.]+$", "match", "once");
                if string(last) ~= b.name
                    add("I7", b.name, "named " + b.name, "named " + last);
                end
            end
        end
        if contains(b.code + " " + b.value, "ic.") && ~any(b.type == ["UnitDelay", "Integrator", "DiscreteIntegrator", "Delay", "Memory"])
            add("I7", b.name, "reads ic.*", "only a state block reads ic.*");
        end
    end

    % ------------------------------------------------------------------------------------------------------
    function ln = lineInto(name)
        ln = [];
        for q = 1:numel(p.lines)
            if p.lines(q).dst == name, ln = p.lines(q); return; end
        end
    end
    function n = directSubs(sinks)
        n = strings(0, 1);
        for q = 1:size(sinks, 1)
            if ~sinks{q, 3} && sinks{q, 1} ~= "" && isSub(sinks{q, 1}), n(end + 1, 1) = sinks{q, 1}; end %#ok<AGROW>
        end
        n = unique(n);
    end
    function n = consumers(sinks)
        n = strings(0, 1);
        for q = 1:size(sinks, 1)
            if sinks{q, 1} ~= "" && byName(sinks{q, 1}).type ~= "Goto", n(end + 1, 1) = sinks{q, 1}; end %#ok<AGROW>
        end
    end
    function tf = tagFedBeforeItsReader(into, directReader)
        % A delay straight in front of its reader, fed by a From of the signal's tag, when the page also has a reader of the current value.
        % It cannot sit before the Goto: the tag would then carry the delayed and the current value under one name (#281, Owner 2026-12-25).
        tf = false;
        if ~directReader || ~isscalar(into) || into.src == "" || byName(into.src).type ~= "From", return; end
        tag = byName(into.src).tag;
        if tag == "", return; end
        producers = find(types == "Goto" & [B.tag] == tag);   % the tag is made on this page by a functional block
        if isempty(producers) || ~any(arrayfun(@(g) chainStartsAtSub(B(g).name), producers)), return; end
        for f = find(types == "From" & [B.tag] == tag & names ~= into.src)
            for q = 1:numel(p.lines)
                L = p.lines(q);
                if L.src == B(f).name && L.dst ~= "" && ~any(byName(L.dst).type == [carry, "Goto", "Terminator"]), tf = true; return; end
            end
        end
    end
    function tf = chainStartsAtSub(name)
        tf = false; cur = name;
        for hop = 1:10
            ln = lineInto(cur);
            if isempty(ln) || ln.src == "", return; end
            t = byName(ln.src).type;
            if t == "SubSystem", tf = true; return; end
            if ~any(t == carry), return; end
            cur = ln.src;
        end
    end
    % sinks of an output: {block, port, viaTag, tag, line index}
    function out = trace(name, port)
        out = cell(0, 6);
        queue = {name, port, false, "", -Inf};
        seen = strings(0, 1);
        while ~isempty(queue)
            cur = queue(1, :); queue(1, :) = [];
            key = string(cur{1}) + "#" + cur{2};
            if any(seen == key), continue; end
            seen(end + 1) = key; %#ok<AGROW>
            for q = 1:numel(p.lines)
                L = p.lines(q);
                if L.src ~= cur{1} || L.sp ~= cur{2} || L.dst == "", continue; end
                d = byName(L.dst);
                if any(d.type == carry)
                    queue(end + 1, :) = {d.name, 1, cur{3}, cur{4}, max(cur{5}, max(L.pts(:, 2)))}; %#ok<AGROW>
                elseif d.type == "Goto"
                    out(end + 1, :) = {d.name, 1, cur{3}, d.tag, q, max(cur{5}, max(L.pts(:, 2)))}; %#ok<AGROW>
                    for f = find(types == "From" & [B.tag] == d.tag)
                        queue(end + 1, :) = {B(f).name, 1, true, d.tag, cur{5}}; %#ok<AGROW>
                    end
                else
                    out(end + 1, :) = {d.name, L.dp, cur{3}, cur{4}, q, max(cur{5}, max(L.pts(:, 2)))}; %#ok<AGROW>
                end
            end
        end
    end
end

function y = rowBottom(B, x, y2)
%ROWBOTTOM Bottom of the row of a back line: the two blocks it joins and every functional block under its span.
    sub = B([B.type] == "SubSystem");
    top = min(x.t, y2.t); bot = max(x.b, y2.b);
    spanL = min(x.l, y2.l); spanR = max(x.r, y2.r);
    inRow = sub([sub.r] > spanL & [sub.l] < spanR & [sub.t] < bot & [sub.b] > top);
    y = max([inRow.b, bot]);
end

function yes = delayAtItsPort(pages, parent, name)
%DELAYATITSPORT True when the page of the subsystem NAME of page PARENT has a Unit Delay straight after an Inport or straight before an Outport.
    yes = false;
    at = find([pages.path] == parent + "/" + name, 1);
    if isempty(at), return, end
    inner = pages(at);
    if isempty(inner.blocks) || isempty(inner.lines), return, end
    kinds = containers.Map(cellstr([inner.blocks.name]), cellstr([inner.blocks.type]));
    for L = reshape(inner.lines, 1, [])
        if L.src == "" || L.dst == "" || ~isKey(kinds, char(L.src)) || ~isKey(kinds, char(L.dst)), continue, end
        if (kinds(char(L.dst)) == "UnitDelay" && kinds(char(L.src)) == "Inport") || (kinds(char(L.src)) == "UnitDelay" && kinds(char(L.dst)) == "Outport")
            yes = true; return
        end
    end
end

function body = bodyOf(code)
%BODYOF The script without its "function" line: there p, ic and k are arguments by necessity (I5 looks at what the body passes on).
    lines = splitlines(code);
    body = join(lines(~startsWith(strtrim(lines), "function" + whitespacePattern)), newline);
end

function s = portSignal(b)
%PORTSIGNAL The name of the signal a port shows: the PortName of a bus element port (its block name cannot be the same), else the block name.
    s = b.name;
    if b.portName ~= "", s = b.portName; end
end

function yes = fedByDelay(pages, path, block, port, depth)
%FEDBYDELAY True when the line into input PORT of BLOCK on page PATH comes from a Unit Delay, Delay or Memory block, through Goto and From pairs of one tag,
%   Rate Transition blocks and ports of pages (the delay may sit on a page above).
    yes = false;
    if depth > 12, return; end
    at = find([pages.path] == path, 1);
    if isempty(at), return; end
    pg = pages(at);
    lines = pg.lines;
    names = [pg.blocks.name];
    if isempty(lines) && all(ismember([pg.blocks.type], ["Inport", "Outport", "SubSystem"]))
        % The page of a Variant Subsystem holds ports and choices without lines: a choice reads the input of the same name.
        owner = pg.blocks(find(names == block, 1));
        if isempty(owner) || port > numel(owner.inLabels), return; end
        src = owner.inLabels(port);
    else
        k = find([lines.dst] == block & [lines.dp] == port, 1);
        if isempty(k), return; end
        src = lines(k).src;
    end
    b = pg.blocks(find(names == src, 1));
    if isempty(b), return; end
    switch b.type
        case {"UnitDelay", "Delay", "Memory"}
            yes = true;
        case "RateTransition"
            yes = fedByDelay(pages, path, b.name, 1, depth + 1);
        case "From"
            if b.tag == "", return; end
            g = pg.blocks([pg.blocks.type] == "Goto" & [pg.blocks.tag] == b.tag);
            yes = ~isempty(g) && fedByDelay(pages, path, g(1).name, 1, depth + 1);
        case "Inport"
            cut = find(char(path) == '/', 1, "last");
            if isempty(cut), return; end
            shown = portSignal(b);
            parentPath = extractBefore(path, cut);
            parent = pages(find([pages.path] == parentPath, 1));
            if isempty(parent), return; end
            owner = parent.blocks(find([parent.blocks.name] == extractAfter(path, cut), 1));
            if isempty(owner), return; end
            % two ports of one name (a signal and its delayed copy now carry the same name): the n-th Inport of that name is the n-th port
            earlier = 0;
            for m = 1:find(names == b.name, 1) - 1
                if pg.blocks(m).type == "Inport" && portSignal(pg.blocks(m)) == shown, earlier = earlier + 1; end
            end
            cand = find(owner.inLabels == shown);
            if earlier + 1 <= numel(cand), yes = fedByDelay(pages, parentPath, owner.name, cand(earlier + 1), depth + 1); end
    end
end
