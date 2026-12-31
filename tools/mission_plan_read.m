function plan = mission_plan_read(s)
%MISSION_PLAN_READ A plan (tools/mission_plan.m) from decoded JSON text: of the page of the window or of a file (issue #416).
%   plan = mission_plan_read(s): only the known fields, in their order and with their types. Error id: mission:plan.
    model = mission_plan(mission_turns());
    try
        steps = repmat(model.steps(1), 1, numel(s.steps));
        for i = 1:numel(s.steps), steps(i) = like(model.steps(1), s.steps(i)); end
        plan = struct("steps", steps, "wind", like(model.wind, s.wind));
    catch
        error("mission:plan", "The steps cannot be read.");
    end
end

function out = like(model, s)
    out = model;
    for name = string(fieldnames(model))'
        value = s.(name);
        if isstring(model.(name)), value = string(value); elseif islogical(model.(name)), value = logical(value); elseif isempty(value), value = NaN; else, value = double(value); end
        assert(isscalar(value));
        out.(name) = value;
    end
end
