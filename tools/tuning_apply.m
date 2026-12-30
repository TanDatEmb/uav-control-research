function tuning_apply(m, d, values)
%TUNING_APPLY Put parameter values into the open model, also while it runs (issue #356).
%   tuning_apply(m, d, values): d describes the controller (tools/px4_tuning.m), values is a struct with one number per parameter to
%   set; the other parameters keep their value. Limits and d.check are tested first: a wrong value raises an error and changes
%   nothing. The values live in the open model only; no file is written and the model is not marked as changed.
%   Error ids: tuning:name, tuning:limit, and those of d.check.
    m = string(m);
    workspace = get_param(m, "ModelWorkspace");
    k = getVariable(workspace, "k").Value;
    for name = string(fieldnames(values))'
        row = d.table(d.table.name == name, :);
        if height(row) ~= 1 || ~isfield(k.(d.place), name), error("tuning:name", "%s is no parameter of %s.", name, d.name); end
        value = values.(name);
        if ~(isa(value, "double") && isscalar(value) && isreal(value) && isfinite(value) && value >= row.min && value <= row.max)
            error("tuning:limit", "%s must be a number from %g to %g.", name, row.min, row.max);
        end
        k.(d.place).(name) = value;
    end
    d.check(k.(d.place));
    dirty = get_param(m, "Dirty");
    restore = onCleanup(@() set_param(m, "Dirty", dirty));
    assignin(workspace, "k", models.tunable(k));
    if any(string(get_param(m, "SimulationStatus")) == ["running", "paused"])
        set_param(m, "SimulationCommand", "update");   % a running simulation takes the new k at its next step
    end
end
