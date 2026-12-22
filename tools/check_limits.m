function rows = check_limits(c, metrics, limits)
%CHECK_LIMITS The requirement limits of one campaign case against its metrics (issue #99).
%   rows = check_limits(c, metrics, limits) takes the case (c.name, c.gates_of), its metrics (eval.caseMetrics) and the table of
%   docs/requirements.csv, and returns one row per limit whose cases column lists c.gates_of: name, id, metric, value, side,
%   limit, unit, pass. side: max value <= limit, below value < limit, min value >= limit. A metric that is missing or NaN is a
%   missed limit. Error id: run_campaign:cases (unknown side).
    mine = limits(arrayfun(@(list) c.gates_of ~= "" && ismember(c.gates_of, split(list)), limits.cases), :);
    n = height(mine);
    value = NaN(n, 1);   % stays NaN, a missed limit, when the run gave no metric
    pass = false(n, 1);
    for k = 1:n
        if isfield(metrics, mine.metric(k))
            value(k) = metrics.(mine.metric(k));
        end
        switch mine.side(k)
            case "max"
                pass(k) = value(k) <= mine.limit(k);
            case "below"
                pass(k) = value(k) < mine.limit(k);
            case "min"
                pass(k) = value(k) >= mine.limit(k);
            otherwise
                error("run_campaign:cases", "%s: unknown side %s.", mine.id(k), mine.side(k));
        end
    end
    rows = table(repmat(string(c.name), n, 1), mine.id, mine.metric, value, mine.side, mine.limit, mine.unit, pass, ...
        'VariableNames', ["name", "id", "metric", "value", "side", "limit", "unit", "pass"]);
end
