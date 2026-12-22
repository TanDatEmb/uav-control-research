function a = neverExceeds(time_s, y, limit, window_s)
%NEVEREXCEEDS Temporal assessment: y stays at or below a limit (issue #99).
%   a = eval.neverExceeds(time_s, y, limit, window_s) takes the Nx1 time (s) and signal y, the limit (unit of y) and the window
%   [start end] (s, both ends included; optional: the whole log). Pass a magnitude (abs, vecnorm) to bound both signs.
%   Fields: pass, worst_value (the largest sample, the first of equal ones), worst_time_s (its time, s).
%   Error id: eval:input (as eval.withinBand).
    if nargin < 4 && ~isempty(time_s)
        window_s = [time_s(1) time_s(end)];
    elseif nargin < 4
        window_s = [0 0];   % rejected with the empty time_s
    end
    if ~isnumeric(limit) || ~isscalar(limit) || isnan(limit)
        error("eval:input", "limit must be a scalar.");
    end
    a = eval.withinBand(time_s, y, [-Inf limit], window_s);
end
