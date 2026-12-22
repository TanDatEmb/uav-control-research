function rows = windowRows(time_s, window_s)
%WINDOWROWS Rows of the samples in [start end] (s, both ends included); error id eval:input.
    if ~isnumeric(time_s) || isempty(time_s) || ~iscolumn(time_s) || ~isreal(time_s) || ~all(isfinite(time_s)) || ~all(diff(time_s) > 0)
        error("eval:input", "time_s must be Nx1, real, finite and ascending.");
    end
    tiny = 1e-9;   % s, far below a sample: the window ends fall on samples
    if ~isnumeric(window_s) || ~isreal(window_s) || numel(window_s) ~= 2 || ~all(isfinite(window_s)) || window_s(1) > window_s(2) ...
            || window_s(1) < time_s(1) - tiny || window_s(2) > time_s(end) + tiny
        error("eval:input", "window_s must be [start end] inside the log.");
    end
    rows = find(time_s >= window_s(1) - tiny & time_s <= window_s(2) + tiny);
    if isempty(rows)
        error("eval:input", "no sample in the window.");
    end
end
