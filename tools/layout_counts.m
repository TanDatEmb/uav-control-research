function counts = layout_counts(findings)
%LAYOUT_COUNTS Count of findings per page and rule: the numbers the ratchet of ADR-0008 D4 compares.
%   counts = layout_counts(findings) returns a table page, rule, count sorted by page and rule.
    if isempty(findings)
        counts = table(strings(0, 1), strings(0, 1), zeros(0, 1), VariableNames=["page", "rule", "count"]);
        return
    end
    [g, page, rule] = findgroups(findings.page, findings.rule);
    counts = table(page, rule, splitapply(@numel, findings.item, g), VariableNames=["page", "rule", "count"]);
    counts = sortrows(counts, ["page", "rule"]);
end
