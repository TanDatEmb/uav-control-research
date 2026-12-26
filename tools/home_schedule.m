function result = home_schedule(p)
%HOME_SCHEDULE The schedule of the model as a table, read from models.firstFlightSchedule (issue #250).
%   result = home_schedule(p) has one row per schedule row, in order: Block, Page (the page of the model), Kind, Rate (of its rate group from
%   p.dt0 to p.dt3, "constant" or "once") and Calls (the function of the row, else its kind). p from home_setup; without it home_setup runs.
    if nargin < 1
        p = home_setup();
    end
    rows = models.firstFlightSchedule();
    block = reshape(string({rows.block}), [], 1);
    scope = reshape(string({rows.scope}), [], 1);
    kind = reshape(string({rows.kind}), [], 1);
    rate = strings(numel(rows), 1);
    calls = strings(numel(rows), 1);
    dts = [p.dt0, p.dt1, p.dt2, p.dt3];
    for r = 1:numel(rows)
        group = regexp(scope(r), "(?<=/)g([0-3])(?=/|$)", "tokens", "once");
        if kind(r) == "constant"
            rate(r) = "constant";
        elseif ~isempty(group)
            rate(r) = compose("%g Hz (g%s)", 1 / dts(str2double(group) + 1), group);
        else
            rate(r) = "once";
        end
        call = regexp(string(rows(r).call), "[A-Za-z][A-Za-z0-9_]*(?:\.[A-Za-z][A-Za-z0-9_]*)+(?=\()", "match", "once");
        if strlength(call) > 0
            calls(r) = call;
        else
            calls(r) = kind(r);   % delay, clock or constant: no function
        end
    end
    page = reshape(extractBefore(models.pagePath(scope + "/" + block) + "/", "/" + block + "/"), [], 1);
    page(ismissing(page)) = scope(ismissing(page));   % the clocks have another name in the model
    result = table(categorical(block), categorical(page), categorical(kind), categorical(rate), categorical(calls), ...
        VariableNames=["Block" "Page" "Kind" "Rate" "Calls"]);
end
