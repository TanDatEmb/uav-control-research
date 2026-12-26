function s = jerkTrajectoryInit(n)
%JERKTRAJECTORYINIT State of n axes for jerkTrajectoryStep and jerkTrajectoryPlan (PX4 v1.18.0 VelocitySmoothing), at rest at 0.
%   Fields, one row per axis: x, v, a (current setpoint: position, velocity, acceleration), x0, v0, a0 (at the last plan),
%   durations (nx3 s: rising, constant, falling acceleration), direction (-1, 0, 1), time_s (since the last plan).
    z = zeros(n, 1);
    s = struct("x", z, "v", z, "a", z, "x0", z, "v0", z, "a0", z, "durations", zeros(n, 3), "direction", z, "time_s", z);
end
