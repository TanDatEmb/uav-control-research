function m = stepMetrics(time_s, y, step_time_s, end_time_s)
%STEPMETRICS Rise, overshoot, settling and steady state of a step response (issue #57).
%   m = eval.stepMetrics(time_s, y, step_time_s, end_time_s) takes the Nx1 time (s) and response y, measured from its value
%   before the step and positive in the direction of the step (any unit), and evaluates the window [step_time_s,
%   end_time_s] (end_time_s optional: the last sample). Fields:
%     steady_state   mean of y over the last 2 s of the window, unit of y (the final value of the other metrics)
%     rise_s         first time at 90 % of the final value minus first time at 10 %
%     overshoot_pct  peak over the final value, percent of the final value, at least 0
%     settle_s       time from the step after which y stays inside the 2 % band about the final value: the sample after
%                    the last one outside (0 if none is outside, Inf if the last sample of the window is)
%   Error id: eval:input (sizes, non-finite values, a window not longer than 2 s, a final value that is not positive).
    if isempty(time_s) || ~iscolumn(time_s) || ~isequal(size(y), size(time_s)) || ~isreal(y) || ~all(isfinite([time_s, y]), "all") ...
            || ~all(diff(time_s) > 0)
        error("eval:input", "time_s and y must be Nx1, real and finite, time_s ascending.");
    end
    if nargin < 4
        end_time_s = time_s(end);
    end
    tiny = 1e-9;   % s, far below a sample: the window ends fall on samples
    if ~isscalar(step_time_s) || ~isscalar(end_time_s) || ~(step_time_s >= time_s(1) - tiny ...
            && end_time_s <= time_s(end) + tiny && end_time_s - step_time_s > 2)
        error("eval:input", "the window must lie inside the log and be longer than 2 s.");
    end
    window = time_s >= step_time_s - tiny & time_s <= end_time_s + tiny;
    t = time_s(window) - step_time_s;
    y = y(window);
    final = mean(y(t >= end_time_s - step_time_s - 2 - tiny));
    if ~(final > 0)   % also NaN: no sample in the last 2 s
        error("eval:input", "the response ends at %g, not in the direction of the step.", final);
    end
    m.steady_state = final;
    m.rise_s = t(find(y >= 0.9 * final, 1)) - t(find(y >= 0.1 * final, 1));
    m.overshoot_pct = max(0, (max(y) - final) / final * 100);
    last = find(abs(y - final) > 0.02 * final, 1, "last");
    if isempty(last)
        m.settle_s = 0;
    elseif last == numel(t)
        m.settle_s = Inf;
    else
        m.settle_s = t(last + 1);
    end
end
