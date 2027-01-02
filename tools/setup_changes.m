function list = setup_changes(D, base, S)
%SETUP_CHANGES What differs between two states of the window Flight setup (issue #405).
%   list = setup_changes(D, base, S): states of tools/setup_state.m, D from tools/setup_description.m. One element per value:
%     group       "Mission", "Vehicle", "Controller" or "Model", the pages of the window
%     field, key  where the value is: S.(field).(key); base.(field).(key) puts it back
%                       For a mission also "steps", "step.<i>.<field>" and "wind.<field>" of tools/mission_plan.m
%                       (tools/setup_put_back.m)
%     label, was, now   text for the list
    list = struct("group", {}, "field", {}, "key", {}, "label", {}, "was", {}, "now", {});
    add("Mission", "mission", "flight", "Flight", base.mission.flight, S.mission.flight);
    steps();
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

    function steps()
        % The mission against that of base, or against its file when base flies another one.
        if isempty(S.mission.own) && (isempty(base.mission.own) || base.mission.flight ~= S.mission.flight), return, end
        mission = setup_mission(S.mission);
        is = mission_plan(mission);
        old = setup_mission(setup_base_mission(base.mission, S.mission));
        was = mission_plan(old);
        if numel(is.steps) ~= numel(was.steps)
            put("steps", "Number of steps", numel(was.steps), numel(is.steps), "");
        else
            for i = 1:numel(is.steps)
                a = was.steps(i); b = is.steps(i);
                if a.kind == "kept" && b.kind == "kept" && ~isequaln(rmfield(old.segments(i), "start_s"), rmfield(mission.segments(i), "start_s"))
                    put("step." + i + ".kind", "Step " + i, "Special", "another special step", "");
                    continue
                end
                if isequal(rmfield(a, "from"), rmfield(b, "from")), continue, end
                if a.kind ~= b.kind
                    put("step." + i + ".kind", "Step " + i, D.mission.kinds.(a.kind), D.mission.kinds.(b.kind), "");
                    continue
                end
                for name = string(fieldnames(D.mission.step))'
                    text = D.mission.step.(name);
                    if ~isequal(a.(name), b.(name)), put("step." + i + "." + name, "Step " + i + " " + text(1), a.(name), b.(name), text(2)); end
                end
            end
        end
        if ~is.wind.on && ~was.wind.on, return, end
        names = string(fieldnames(D.mission.wind))';
        if is.wind.on ~= was.wind.on, names = "on"; elseif ~is.wind.gust || ~was.wind.gust, names = names(~startsWith(names, "gust_")); end
        for name = names
            text = D.mission.wind.(name);
            if isequal(was.wind.(name), is.wind.(name)), continue, end
            if name == "gust_hold_m" && min(was.wind.(name), is.wind.(name)) < 0
                put("wind." + name, text(1), stays(was.wind.(name)), stays(is.wind.(name)), "");
                continue
            end
            put("wind." + name, text(1), was.wind.(name), is.wind.(name), text(2));
        end
    end

    function put(key, label, was, now, unit)
        list(end + 1) = struct("group", "Mission", "field", "mission", "key", key, "label", label, "was", show(was), "now", strip(show(now) + " " + unit));
    end

    function add(group, field, key, label, was, now)
        if ~isequal(base.(field).(key), S.(field).(key))
            list(end + 1) = struct("group", group, "field", field, "key", key, "label", label, "was", was, "now", strip(now));
        end
    end
end

function s = stays(hold)
    s = hold + " m";
    if hold < 0, s = "to the end"; end
end

function s = show(v)
    if islogical(v), words = ["off", "on"]; s = words(v + 1); elseif isstring(v), s = v; else, s = number(v); end
end

function s = number(v)
    if isscalar(unique(v)), v = v(1); end   % one angle for all motors
    s = join(compose("%.5g", v), ", ");
end
