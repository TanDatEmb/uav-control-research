function r = layout_gate(kind, varargin)
%LAYOUT_GATE The rules of the layout ratchet of the frozen model (ADR-0008 D4), as pure functions the tests can try.
%   t = layout_gate("read", file, which)          read tests/baselines/layout_pages.csv ("pages": page, origin, pr) or layout_moved.csv
%                                                 ("moved": page, item, rule, issue); a missing or misnamed file is an error, a file with a header only is empty
%   t = layout_gate("empty", which)               the empty table of that kind
%   o = layout_gate("group", pages, page)         the name of the group of pages a page belongs to: pages joined by a row of the table (a page came from an origin; one
%                                                 old page can feed several new pages and a new page can have several origins) form one group; a page without a row is alone
%   t = layout_gate("rises", cur, base, pages)    rows (group, rule, count, allowed) where the findings of a group of pages, together, are more than the baseline allows; moving a block or a page is free, a rise is not
%   s = layout_gate("moved", F, keys, list)       struct: unlisted = findings on new or moved blocks (KEYS from layout_changed) that no list row names
%                                                 (page, the exact item of the finding, rule), stale = list rows whose finding does not exist any more
%   t = layout_gate("added", cur, base)           rows of the list CUR that BASE does not have (page, item, rule)
%   t = layout_gate("unbacked", added, pagesCur, pagesBase, baseFindings)   added list rows whose page is neither a page nor an origin of a row the page table added,
%                                                 and whose finding (page, item, rule) the base model does not already have (BASEFINDINGS, from the lint of the base model)
%   t = layout_gate("issues", list, stateOf)      list rows whose owning issue is not open; STATEOF maps an issue number to "OPEN" or another state
    switch kind
        case "read",     r = readTable(varargin{:});
        case "empty",    r = emptyTable(varargin{:});
        case "group",    r = groupOf(varargin{:});
        case "rises",    r = rises(varargin{:});
        case "moved",    r = moved(varargin{:});
        case "added",    r = added(varargin{:});
        case "unbacked", r = unbacked(varargin{:});
        case "issues",   r = issues(varargin{:});
        otherwise, error("layout_gate:kind", "unknown kind %s", kind);
    end
end

function vars = columns(which)
    switch string(which)
        case "pages", vars = ["page", "origin", "pr"];
        case "moved", vars = ["page", "item", "rule", "issue"];
        otherwise, error("layout_gate:kind", "unknown table %s", string(which));
    end
end

function t = emptyTable(which)
    vars = columns(which);
    t = table(strings(0, 1), strings(0, 1), strings(0, 1), VariableNames=["page", "origin", "pr"]);
    if string(which) == "moved", t = table(strings(0, 1), strings(0, 1), strings(0, 1), strings(0, 1), VariableNames=vars); end
end

function t = readTable(file, which)
    vars = columns(which);
    assert(isfile(file), "layout_gate:missing", "%s is missing", file);
    assert(~isempty(strtrim(fileread(file))), "layout_gate:empty", "%s is empty: it needs at least its header %s", file, strjoin(vars, ","));
    opt = detectImportOptions(file, Delimiter=",");
    assert(isequal(string(opt.VariableNames), vars), "layout_gate:columns", "%s must have the columns %s", file, strjoin(vars, ", "));
    opt = setvartype(opt, cellstr(vars), "string");
    t = readtable(file, opt);
    for v = vars, assert(all(~ismissing(t.(v)) & strlength(strtrim(t.(v))) > 0), "layout_gate:blank", "%s has an empty %s", file, v); end
    if string(which) == "pages", key = t.page + "|" + t.origin; else, key = t.page + "|" + t.item + "|" + t.rule; end
    assert(numel(unique(key)) == height(t), "layout_gate:repeat", "%s names a row twice", file);
    if string(which) == "pages", assert(all(t.page ~= t.origin), "layout_gate:cycle", "%s has a page that came from itself", file); end
    num = vars(end);
    assert(all(matches(t.(num), digitsPattern) & double(t.(num)) >= 1), "layout_gate:number", "the %s column of %s must hold positive whole numbers", num, file);
end

function o = groupOf(pages, page)
    o = groupsOf(pages, string(page));
end

function o = groupsOf(pages, names)
%GROUPSOF The group of each of NAMES: the smallest page name among those joined by the table (connected pages), else the name itself.
    nodes = unique([pages.page; pages.origin]);
    o = names(:);
    if isempty(nodes), return; end
    [~, i] = ismember(pages.page, nodes); [~, j] = ismember(pages.origin, nodes);
    comp = conncomp(graph(i, j, [], numel(nodes)));
    least = strings(max(comp), 1);
    for c = 1:max(comp), m = sort(nodes(comp == c)); least(c) = m(1); end
    [found, k] = ismember(o, nodes);
    o(found) = least(comp(k(found)));
end

function t = rises(cur, base, pages)
    cur = grouped(cur, pages); base = grouped(base, pages);
    allowed = zeros(height(cur), 1);
    [~, ia, ib] = intersect(cur.key, base.key);
    allowed(ia) = base.count(ib);
    t = cur(cur.count > allowed, :);
    t.allowed = allowed(cur.count > allowed);
    t.key = [];
end

function g = grouped(counts, pages)
    origin = groupsOf(pages, counts.page);
    key = origin + "|" + counts.rule;
    [u, ~, j] = unique(key);
    total = accumarray(j, counts.count);
    first = arrayfun(@(i) find(j == i, 1), (1:numel(u))');
    g = table(origin(first), counts.rule(first), total, u, VariableNames=["group", "rule", "count", "key"]);
end

function s = moved(F, keys, list)
    onChanged = false(height(F), 1);
    named = false(height(F), 1);
    used = false(height(list), 1);
    for r = 1:height(F)
        names = extractBefore(split(F.item(r), ">") + ":", ":");
        onChanged(r) = any(ismember(F.page(r) + "|" + names, keys));
        k = find(list.page == F.page(r) & list.rule == F.rule(r) & list.item == F.item(r), 1);
        if ~isempty(k), used(k) = true; end
        if ~isempty(k) && onChanged(r), named(r) = true; end
    end
    s.unlisted = F(onChanged & ~named, :);
    s.stale = list(~used, :);
end

function t = added(cur, base)
    t = cur(~ismember(cur.page + "|" + cur.item + "|" + cur.rule, base.page + "|" + base.item + "|" + base.rule), :);
end

function t = unbacked(addedRows, pagesCur, pagesBase, baseFindings)
    newRows = pagesCur(~ismember(pagesCur.page + "|" + pagesCur.origin, pagesBase.page + "|" + pagesBase.origin), :);
    ok = ismember(addedRows.page, [newRows.page; newRows.origin]);
    if nargin > 3 && ~isempty(baseFindings)
        % a finding the base model has too is not new: the page was redrawn, not split, and the list names what it already carried
        ok = ok | ismember(addedRows.page + "|" + addedRows.item + "|" + addedRows.rule, baseFindings.page + "|" + baseFindings.item + "|" + baseFindings.rule);
    end
    t = addedRows(~ok, :);
end

function t = issues(list, stateOf)
    n = double(list.issue);
    assert(all(isfinite(n) & n >= 1 & n == round(n)), "layout_gate:number", "an owning issue must be a positive whole number");
    bad = false(height(list), 1);
    state = dictionary(double.empty, string.empty);
    for k = 1:height(list)
        if ~isKey(state, n(k)), state(n(k)) = string(stateOf(n(k))); end
        bad(k) = state(n(k)) ~= "OPEN";
    end
    t = list(bad, :);
end
