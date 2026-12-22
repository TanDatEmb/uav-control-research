function m = hoverMetrics(time_s, state, position_ned_m, q_wb, window_s)
%HOVERMETRICS Largest position and attitude error from a hover point over a time window (issue #57).
%   m = eval.hoverMetrics(time_s, state, position_ned_m, q_wb, window_s) takes the truth state (Nx13: position NED, velocity,
%   quaternion wxyz, body rates), the hover position (3x1, m NED), the hover attitude (4x1 unit quaternion) and the window
%   [start end] (s, both ends included). Fields:
%     position_error_max_m      largest distance from the hover position, m
%     attitude_error_max_rad    largest rotation angle between the attitude and q_wb, rad
%   Error id: eval:input (sizes, non-finite values, a window outside the log).
    if ~iscolumn(time_s) || ~isequal(size(state), [numel(time_s) 13]) || ~all(isfinite(state), "all") ...
            || ~isequal(size(position_ned_m), [3 1]) || ~isequal(size(q_wb), [4 1]) || numel(window_s) ~= 2
        error("eval:input", "state must be Nx13 and finite, position_ned_m 3x1, q_wb 4x1, window_s [start end].");
    end
    tiny = 1e-9;   % s, far below a sample
    if window_s(1) < time_s(1) - tiny || window_s(2) > time_s(end) + tiny || window_s(1) >= window_s(2)
        error("eval:input", "the window must lie inside the log.");
    end
    rows = find(time_s >= window_s(1) - tiny & time_s <= window_s(2) + tiny);
    m.position_error_max_m = max(vecnorm(state(rows, 1:3) - position_ned_m', 2, 2));
    inverse = frames.quatConjugate(q_wb);
    angle = 0;
    for k = rows'
        qe = frames.quatMultiply(inverse, state(k, 7:10)');
        angle = max(angle, 2 * atan2(norm(qe(2:4)), abs(qe(1))));   % accurate at small angles, unlike acos
    end
    m.attitude_error_max_rad = angle;
end
