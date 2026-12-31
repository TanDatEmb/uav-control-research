function T = setup_put_back(T, base, item)
%SETUP_PUT_BACK One value of a state as it is in base (issue #405).
%   T = setup_put_back(T, base, item): states of tools/setup_state.m, item an element of tools/setup_changes.m.
    if item.field ~= "mission"
        T.(item.field).(item.key) = base.(item.field).(item.key);
        return
    end
    if item.key == "flight", T.mission = base.mission; return, end
    was = setup_mission(setup_base_mission(base.mission, T.mission));
    mission = setup_mission(T.mission);
    plan = mission_plan(mission);
    old = mission_plan(was);
    at = split(item.key, ".");
    switch at(1)
        case "steps", mission = with(mission, was, ["segments", "duration_s"]);
        case "step"
            i = str2double(at(2));
            if at(3) == "kind", names = string(fieldnames(old.steps))'; else, names = at(3); end
            for name = setdiff(names, "from"), plan.steps(i).(name) = old.steps(i).(name); end
            mission = mission_from_plan(mission, plan);
        case "wind"
            if at(2) == "on"
                mission = with(mission, was, ["environment", "levels"]);
            else
                plan.wind.(at(2)) = old.wind.(at(2));
                mission = mission_from_plan(mission, plan);
            end
    end
    T.mission.own = setup_own(T.mission.flight, mission);
end

function a = with(a, b, names)
    for name = names
        if isfield(b, name), a.(name) = b.(name); elseif isfield(a, name), a = rmfield(a, name); end
    end
end
