function s = jerkTrajectoryStep(s, dt, stretch, max_jerk)
%JERKTRAJECTORYSTEP Advance the planned trajectory by dt (PX4 v1.18.0 VelocitySmoothing::updateTraj).
%   s = jerkTrajectoryStep(s, dt, stretch, max_jerk): stretch (nx1, 0 to 1) slows an axis down, max_jerk is a scalar.
    for i = 1:numel(s.x)
        s.time_s(i) = s.time_s(i) + dt * stretch(i);
        rest = s.time_s(i);
        t = min(rest, s.durations(i, 1));
        [x, v, a] = advance(s.x0(i), s.v0(i), s.a0(i), s.direction(i) * max_jerk, t);
        rest = rest - t;
        if rest > 0
            t = min(rest, s.durations(i, 2));
            [x, v, a] = advance(x, v, a, 0, t);
            rest = rest - t;
        end
        if rest > 0
            t = min(rest, s.durations(i, 3));
            [x, v, a] = advance(x, v, a, -s.direction(i) * max_jerk, t);
            rest = rest - t;
        end
        if rest > 0
            [x, v, a] = advance(x, v, 0, 0, rest);
        end
        s.x(i) = x;
        s.v(i) = v;
        s.a(i) = a;
    end
end

function [x, v, a] = advance(x0, v0, a0, j, t)
% evaluatePoly
    a = a0 + j * t;
    v = v0 + a0 * t + 0.5 * j * t ^ 2;
    x = x0 + v0 * t + 0.5 * a0 * t ^ 2 + j * t ^ 3 / 6;
end
