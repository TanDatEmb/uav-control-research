function own = setup_own(flight, mission)
%SETUP_OWN The field own of a choice (tools/setup_state.m): [] when the mission is the one of its file (issue #416).
%   own = setup_own(flight, mission). A mission whose plan (tools/mission_plan.m) is that of the file counts as the file.
    own = mission;
    file = feval(flight);
    a = mission_plan(mission); b = mission_plan(file);
    if ~isequal(rmfield(a.steps, "from"), rmfield(b.steps, "from")) || ~isequal(a.wind, b.wind), return, end
    for i = find([a.steps.kind] == "kept")   % the plan does not show what is in them
        if ~isequaln(rmfield(mission.segments(i), "start_s"), rmfield(file.segments(i), "start_s")), return, end
    end
    own = [];
end
