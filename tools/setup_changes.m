function list = setup_changes(D, base, S)
%SETUP_CHANGES What differs between two states of the window Flight setup (issue #405).
%   list = setup_changes(D, base, S): states of tools/setup_state.m, D from tools/setup_description.m. One element per value:
%     group       "Mission", "Vehicle", "Controller" or "Model", the pages of the window
%     field, key  where the value is: S.(field).(key); base.(field).(key) puts it back
%     label, was, now   text for the list
    list = struct("group", {}, "field", {}, "key", {}, "label", {}, "was", {}, "now", {});
    add("Mission", "mission", "flight", "Flight", base.mission.flight, S.mission.flight);
    for i = 1:height(D.vehicle.table)
        row = D.vehicle.table(i, :);
        add("Vehicle", "vehicle", row.name, row.label, number(base.vehicle.(row.name)), number(S.vehicle.(row.name)) + " " + row.unit);
    end
    for name = string(fieldnames(S.gains))'
        unit = D.controller.table.unit(D.controller.table.name == name);
        if isempty(unit) || unit == "-", unit = ""; end
        add("Controller", "gains", name, name, number(base.gains.(name)), number(S.gains.(name)) + " " + unit);
    end
    for part = D.parts
        text = @(levels) part.text(part.member == string(levels.(part.part)));
        add("Model", "levels", part.part, part.label, text(base.levels), text(S.levels));
    end

    function add(group, field, key, label, was, now)
        if ~isequal(base.(field).(key), S.(field).(key))
            list(end + 1) = struct("group", group, "field", field, "key", key, "label", label, "was", was, "now", strip(now));
        end
    end
end

function s = number(v)
    if isscalar(unique(v)), v = v(1); end   % one angle for all motors
    s = join(compose("%.5g", v), ", ");
end
