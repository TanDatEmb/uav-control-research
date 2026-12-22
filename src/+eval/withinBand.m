function a = withinBand(time_s, y, band, window_s)
%WITHINBAND Temporal assessment: y stays inside [low high] over a time window (issue #99).
%   a = eval.withinBand(time_s, y, band, window_s) takes the Nx1 time (s) and signal y (any unit), the band [low high] (one
%   limit may be infinite) and the
%   window [start end] (s, both ends included). A sample on a limit is inside. Fields:
%     pass          true when every sample of the window is inside the band
%     worst_value   the sample farthest outside the band, or closest to a limit when all are inside (the first of equal ones)
%     worst_time_s  its time, s
%   Error id: eval:input (sizes, non-finite values, a window outside the log or without a sample).
    rows = windowRows(time_s, window_s);
    if ~isnumeric(y) || ~isreal(y) || ~isequal(size(y), size(time_s)) || ~all(isfinite(y))
        error("eval:input", "y must be real, finite and as long as time_s.");
    end
    if ~isnumeric(band) || ~isreal(band) || numel(band) ~= 2 || any(isnan(band)) || band(1) > band(2) || ~any(isfinite(band))
        error("eval:input", "band must be [low high] with at least one finite limit.");
    end
    [excess, k] = max(max(band(1) - y(rows), y(rows) - band(2)));   % positive outside the band
    a = struct("pass", excess <= 0, "worst_value", y(rows(k)), "worst_time_s", time_s(rows(k)));
end
