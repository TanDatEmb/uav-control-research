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
            if at(3) == "kind"   % the whole step, also one that the page cannot make
                durations = diff([mission.segments.start_s, mission.duration_s]);
                durations(i) = old.steps(i).duration_s;
                starts = [0, cumsum(round(durations / 0.02))] / 50;
                mission.segments(i) = was.segments(i);
                for j = 1:numel(durations), mission.segments(j).start_s = starts(j); end
                mission.duration_s = starts(end);
            else
                plan.steps(i).(at(3)) = old.steps(i).(at(3));
                mission = mission_from_plan(mission, plan);
            end
        case "wind"
            if at(2) == "on"
                mission = with(mission, was, ["environment", "levels"]);
            else
                names = at(2);
                if names == "gust", names = ["gust", "gust_start_s", "gust_length_m", "gust_hold_m"]; end
                if names(1) == "gust" && old.wind.gust && plan.wind.turbulence == "none", names = [names, "turbulence"]; end   % one needs the other
                for name = names, plan.wind.(name) = old.wind.(name); end
                if plan.wind.turbulence == "none", plan.wind.gust = false; end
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
