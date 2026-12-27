function log_window(m, window_s)
%LOG_WINDOW An endless flight (StopTime inf) logs its last 10 minutes only (issue #316).
%   log_window(m) runs at every start of the model (InitFcn, through tools/canvas_values.m). With StopTime inf it overrides the
%   signal logging of the open model: every signal keeps its last 600 s, and the 4 kHz signals are logged at 500 Hz, the rate of
%   the estimator. in_contact has no limit, because a limited signal is not shown during the run and a lamp reads it: it is
%   logged at 25 Hz from the start. With any other StopTime the override of this function is taken back and the model logs as its ports say: every
%   sample, esc_status every 8th.
%   An override that somebody else set stays, whatever the StopTime is. The model is not marked as changed.
%   log_window(m, window_s) sets the override for another length whatever the StopTime is (for tests).
    direct = nargin > 1;
    if ~direct, window_s = 600; end
    endless = direct || isinf(str2double(get_param(m, "StopTime")));
    now = get_param(m, "DataLoggingOverride");
    if ~endless && string(now.LoggingMode) ~= "OverrideSignals", return, end
    limited = lastPart(m, window_s);
    foreign = string(now.LoggingMode) == "OverrideSignals" && ~isequal(rows(now), rows(limited));
    if foreign && ~direct, return, end
    dirty = get_param(m, "Dirty");
    if endless
        set_param(m, "DataLoggingOverride", limited);
    else
        now.LoggingMode = 'LogAllAsSpecifiedInModel'; now.Signals = [];
        set_param(m, "DataLoggingOverride", now);
    end
    set_param(m, "Dirty", dirty);
end

function list = rows(info)
    % The settings of an override as text. The objects themselves differ after a run, isequal on them does not see our own.
    list = strings(1, numel(info.Signals));
    for i = 1:numel(list)
        a = info.Signals(i); b = a.LoggingInfo;
        list(i) = join([string(a.BlockPath.getBlock(1)), string(a.OutputPortIndex), string(b.DataLogging), string(b.LoggingName), ...
            string(b.DecimateData), string(b.Decimation), string(b.LimitDataPoints), string(b.MaxPoints)], "|");
    end
    list = sort(list);
end

function info = lastPart(m, window_s)
    info = Simulink.SimulationData.ModelLoggingInfo.createFromModel(char(m));
    info.LoggingMode = 'OverrideSignals';
    p = getVariable(get_param(m, "ModelWorkspace"), "p");
    period = periods(p);
    for i = 1:numel(info.Signals)
        row = info.Signals(i).LoggingInfo;
        name = string(row.LoggingName);
        assert(isKey(period, name), "log_window:signal", "No rate known for the logged signal %s.", name);
        step = period(name);
        if name == "in_contact"
            every = round(0.04 / step);
        else
            every = max(1, round(p.dt1 / step));   % 1 for the slower groups and the constant
            row.LimitDataPoints = true;
            if isinf(step), row.MaxPoints = 1; else, row.MaxPoints = round(window_s / (step * every)) + 1; end
        end
        row.DecimateData = every > 1;
        if every > 1, row.Decimation = every; end
        info.Signals(i).LoggingInfo = row;
    end
end

function period = periods(p)
    % Signal name -> period, s, from the rate group of the block that makes it.
    period = dictionary("actuator_outputs_prev_g0", p.dt0);   % the Rate Transition to G0 is no row of the table
    steps = [p.dt0, p.dt1, p.dt2, p.dt3];
    table = models.firstFlightSchedule();
    for row = table([table.inModel])   % the others make the same signals at another rate
        step = inf;   % a constant
        group = regexp(row.scope, "/g([0-3])", "tokens", "once");
        if ~isempty(group), step = steps(str2double(group(1)) + 1); end
        period(row.outputs(:, 1)) = step;
    end
end
