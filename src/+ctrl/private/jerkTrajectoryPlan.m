function s = jerkTrajectoryPlan(s, vel_sp, max_vel, max_acc, max_jerk)
%JERKTRAJECTORYPLAN Durations of the jerk-limited way to vel_sp, all axes as long as the slowest one.
%   s = jerkTrajectoryPlan(s, vel_sp, max_vel, max_acc, max_jerk): vel_sp, max_vel and max_acc are nx1, max_jerk a scalar.
%   Mirrors PX4 v1.18.0 VelocitySmoothing: updateDurations, then timeSynchronization.
    tiny = double(eps("single"));
    n = numel(s.x);
    s.x0 = s.x;
    s.v0 = s.v;
    s.a0 = s.a;
    s.time_s = zeros(n, 1);
    dv = zeros(n, 1);
    total = zeros(n, 1);
    for i = 1:n
        target = pxConstrain(vel_sp(i), -max_vel(i), max_vel(i));
        % velocity left when the acceleration is brought to zero at once: decides the direction of the first jerk
        coast = s.v(i);
        if abs(s.a(i)) > tiny
            coast = coast + 0.5 * s.a(i) * abs(s.a(i)) / max_jerk;
        end
        s.direction(i) = sign(target - coast);
        if s.direction(i) == 0
            s.direction(i) = sign(s.a(i));
        end
        dv(i) = target - s.v(i);
        s.durations(i, :) = fastest(s.a(i), dv(i), s.direction(i) * max_jerk, max_acc(i));
        total(i) = sum(s.durations(i, :));
    end
    [longest, slowest] = max(total);
    if longest > tiny
        for i = 1:n
            if i ~= slowest && total(i) < longest
                s.durations(i, :) = givenTime(longest, s.a(i), dv(i), s.direction(i) * max_jerk, max_acc(i));
            end
        end
    end
end

function T = fastest(a0, dv, j, max_acc)
% updateDurationsMinimizeTotalTime; j is signed
    T = zeros(1, 3);
    tiny = double(eps("single"));
    if abs(j) <= tiny
        return
    end
    t1 = 0;
    delta = 2 * a0 ^ 2 + 4 * j * dv;
    if delta >= 0
        t1 = choose((-a0 + 0.5 * sqrt(delta)) / j, (-a0 - 0.5 * sqrt(delta)) / j, a0 / j, Inf);
        t1 = max(limitAcceleration(a0, j, t1, max_acc), 0);
    end
    t3 = max(a0 / j + t1, 0);
    t2 = 0;
    peak = a0 + j * t1;
    if abs(peak) > tiny
        t2 = max((-0.5 * t1 ^ 2 * j - t1 * t3 * j - t1 * a0 + 0.5 * t3 ^ 2 * j - t3 * a0 + dv) / peak, 0);
    end
    T = [t1, t2, t3];
end

function T = givenTime(total, a0, dv, j, max_acc)
% updateDurationsGivenTotalTime; j is signed
    T = zeros(1, 3);
    if abs(j) <= double(eps("single"))
        return
    end
    t1 = 0;
    delta = total ^ 2 * j ^ 2 + 2 * total * a0 * j - a0 ^ 2 - 4 * j * dv;
    if delta >= 0
        b = j * total - a0;
        t1 = choose(max((b - sqrt(delta)) / (2 * j), 0), max((b + sqrt(delta)) / (2 * j), 0), a0 / j, total);
        t1 = limitAcceleration(a0, j, t1, max_acc);   % below 0 when a0 is above max_acc: a then jumps to max_acc, as in PX4
    end
    t3 = max(a0 / j + t1, 0);
    T = [t1, max(total - t1 - t3, 0), t3];
end

function t1 = choose(first, second, offset, total)
% The first candidate with t1 >= 0 and t3 = t1 + offset >= 0 that fits into total, else 0.
    t1 = 0;
    if first >= 0 && first + offset >= 0 && 2 * first + offset <= total
        t1 = first;
    elseif second >= 0 && second + offset >= 0 && 2 * second + offset <= total
        t1 = second;
    end
end

function t1 = limitAcceleration(a0, j, t1, max_acc)
% saturateT1ForAccel
    peak = a0 + j * t1;
    if peak > max_acc
        t1 = (max_acc - a0) / j;
    elseif peak < -max_acc
        t1 = (-max_acc - a0) / j;
    end
end
