function result = home_schedule(p)
%HOME_SCHEDULE The schedule of the model as a table, read from models.firstFlightSchedule (issue #250).
%   result = home_schedule(p) has one row per schedule row, in order: Block, Page (the scope), Kind, Rate_Hz (of its rate group,
%   from p.dt0 to p.dt3) and Calls (the function of the row). p from home_setup; without it home_setup runs.
    if nargin < 1
        p = home_setup();
    end
    rows = models.firstFlightSchedule();
    block = reshape(string({rows.block}), [], 1);
    scope = reshape(string({rows.scope}), [], 1);
    kind = reshape(string({rows.kind}), [], 1);
    rate = NaN(numel(rows), 1);
    calls = strings(numel(rows), 1);
    dts = [p.dt0, p.dt1, p.dt2, p.dt3];
    for r = 1:numel(rows)
        group = regexp(scope(r), "g([0-3])$", "tokens", "once");
        if ~isempty(group)
            rate(r) = 1 / dts(str2double(group) + 1);
        end
        call = regexp(string(rows(r).call), "[A-Za-z][A-Za-z0-9_]*(?:\.[A-Za-z][A-Za-z0-9_]*)+(?=\()", "match", "once");
        if ~isempty(call), calls(r) = call; end
    end
    result = table(cellstr(block), cellstr(scope), cellstr(kind), rate, cellstr(calls), VariableNames=["Block" "Page" "Kind" "Rate_Hz" "Calls"]);
end
