function r = layout_gate(kind, varargin)
%LAYOUT_GATE The rules of the layout ratchet of the frozen model (ADR-0008 D4), as pure functions the tests can try.
%   t = layout_gate("read", file, which)          read tests/baselines/layout_pages.csv ("pages": page, origin, pr) or
%                                                 layout_moved.csv ("moved": page, block, rule, issue); an empty file is an empty table
%   o = layout_gate("origin", pages, page)        the old page a page came from (follows the table; a page without a row is its own origin)
%   t = layout_gate("rises", cur, base, pages)    rows (origin, rule, count, allowed) where the findings of an origin and all pages that came from it,
%                                                 together, are more than the baseline allows; moving a block or a page is free, a rise is not
%   s = layout_gate("moved", F, keys, list)       struct: unlisted = findings on new or moved blocks (KEYS from layout_changed) that no list row names,
%                                                 stale = list rows that name no finding any more (the list may only shrink)
%   t = layout_gate("issues", list, stateOf)      list rows whose owning issue is not open; STATEOF maps an issue number to "OPEN" or another state
    switch kind
        case "read",   r = readTable(varargin{:});
        case "origin", r = originOf(varargin{:});
        case "rises",  r = rises(varargin{:});
        case "moved",  r = moved(varargin{:});
        case "issues", r = issues(varargin{:});
        otherwise, error("layout_gate:kind", "unknown kind %s", kind);
    end
end

function t = readTable(file, which)
    if which == "pages", vars = ["page", "origin", "pr"]; else, vars = ["page", "block", "rule", "issue"]; end
    if isfile(file) && ~isempty(strtrim(fileread(file)))
        opt = detectImportOptions(file, Delimiter=",");
        opt = setvartype(opt, cellstr(vars), "string");
        t = readtable(file, opt);
    else
        t = table(strings(0, 1), strings(0, 1), strings(0, 1), VariableNames=["page", "origin", "pr"]);
        if which ~= "pages", t = table(strings(0, 1), strings(0, 1), strings(0, 1), strings(0, 1), VariableNames=vars); end
    end
    assert(isequal(string(t.Properties.VariableNames), vars), "layout_gate:columns", "%s must have the columns %s", file, strjoin(vars, ", "));
    t = t(:, vars);
    if which == "pages"
        assert(numel(unique(t.page)) == height(t), "layout_gate:repeat", "%s names a page twice", file);
    else
        assert(all(~ismissing(t.issue) & ~isnan(double(t.issue))), "layout_gate:issue", "every row of %s needs the number of its owning issue", file);
    end
end

function o = originOf(pages, page)
    o = string(page);
    for step = 1:numel(pages.page) + 1
        k = find(pages.page == o, 1);
        if isempty(k), return; end
        o = pages.origin(k);
    end
    error("layout_gate:cycle", "the page table has a cycle at %s", page);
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
    origin = strings(height(counts), 1);
    for k = 1:height(counts), origin(k) = originOf(pages, counts.page(k)); end
    key = origin + "|" + counts.rule;
    [u, ~, j] = unique(key);
    total = accumarray(j, counts.count);
    first = arrayfun(@(i) find(j == i, 1), (1:numel(u))');
    g = table(origin(first), counts.rule(first), total, u, VariableNames=["origin", "rule", "count", "key"]);
end

function s = moved(F, keys, list)
    onChanged = false(height(F), 1);
    named = false(height(F), 1);
    used = false(height(list), 1);
    for r = 1:height(F)
        names = split(F.item(r), [">", ":"]);
        onChanged(r) = any(ismember(F.page(r) + "|" + names, keys));
        for k = 1:height(list)
            if list.page(k) == F.page(r) && list.rule(k) == F.rule(r) && any(names == list.block(k))
                named(r) = true; used(k) = true;
            end
        end
    end
    s.unlisted = F(onChanged & ~named, :);
    s.stale = list(~used, :);
end

function t = issues(list, stateOf)
    bad = false(height(list), 1);
    for k = 1:height(list), bad(k) = string(stateOf(double(list.issue(k)))) ~= "OPEN"; end
    t = list(bad, :);
end
