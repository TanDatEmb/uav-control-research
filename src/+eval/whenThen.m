function a = whenThen(time_s, when, then, within_s)
%WHENTHEN Temporal assessment: each time "when" becomes true, "then" is true at most within_s later (issue #99).
%   a = eval.whenThen(time_s, when, then, within_s) takes the Nx1 time (s), two Nx1 logical signals and the time limit (s).
%   A trigger is a rising edge of "when", or its first sample when that is true. The delay of a trigger runs to the first
%   sample at or after it with "then" true; it is Inf when the log ends without one. Fields:
%     pass          true when no delay is longer than within_s
%     worst_value   the longest delay, s
%     worst_time_s  the time of its trigger, s (the first of equal ones)
%   Error ids: eval:input (sizes, types), eval:noTrigger ("when" never becomes true: no evidence, not a pass).
    if isempty(time_s)
        error("eval:input", "time_s is empty.");
    end
    windowRows(time_s, [time_s(1) time_s(end)]);   % checks time_s
    if ~islogical(when) || ~islogical(then) || ~isequal(size(when), size(time_s)) || ~isequal(size(then), size(time_s))
        error("eval:input", "when and then must be logical and as long as time_s.");
    end
    if ~isnumeric(within_s) || ~isreal(within_s) || ~isscalar(within_s) || ~isfinite(within_s) || within_s < 0
        error("eval:input", "within_s must be a finite real scalar, at least 0.");
    end
    triggers = find(when & ~[false; when(1:end - 1)]);
    if isempty(triggers)
        error("eval:noTrigger", "the condition never becomes true.");
    end
    delay = Inf(numel(triggers), 1);
    for k = 1:numel(triggers)
        answer = find(then(triggers(k):end), 1);
        if ~isempty(answer)
            delay(k) = time_s(triggers(k) + answer - 1) - time_s(triggers(k));
        end
    end
    [longest, k] = max(delay);
    a = struct("pass", longest <= within_s + 1e-9, "worst_value", longest, "worst_time_s", time_s(triggers(k)));   % 1e-9 s: rounding
end
