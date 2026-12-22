function a = neverExceeds(time_s, y, limit, window_s)
%NEVEREXCEEDS Temporal assessment: y stays at or below a limit (issue #99).
%   a = eval.neverExceeds(time_s, y, limit, window_s) takes the Nx1 time (s) and signal y, the limit (unit of y; Inf only
%   reports the largest sample) and the window [start end] (s, both ends included; optional: the whole log). Pass a magnitude
%   (abs, vecnorm) to bound both signs.
%   Fields: pass, worst_value (the largest sample, the first of equal ones), worst_time_s (its time, s).
%   Error id: eval:input (as eval.withinBand).
    if nargin < 4 && ~isempty(time_s)
        window_s = [time_s(1) time_s(end)];
    elseif nargin < 4
        window_s = [0 0];   % rejected with the empty time_s
    end
    if ~isnumeric(limit) || ~isreal(limit) || ~isscalar(limit) || isnan(limit)
        error("eval:input", "limit must be a real scalar.");
    end
    rows = windowRows(time_s, window_s);
    if ~isnumeric(y) || ~isreal(y) || ~isequal(size(y), size(time_s)) || ~all(isfinite(y))
        error("eval:input", "y must be real, finite and as long as time_s.");
    end
    [worst, k] = max(y(rows));
    a = struct("pass", worst <= limit, "worst_value", worst, "worst_time_s", time_s(rows(k)));
end
