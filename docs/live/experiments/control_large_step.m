function result = control_large_step(c)
%CONTROL_LARGE_STEP Experiment 4 of docs/live/math_control.m: a step of the position beyond the limits; c from control_data.
%   Fields: time (s), position, speed, acceleration (program), limit_speed, limit_acceleration (equation (14)).
    r = control_results(c);
    top = c.gains.MPC_XY_VEL_MAX;
    distance = 3 * (top / r.position + top^2 / (2 * r.acceleration));
    time = 0:c.dt3:distance / top + top / r.acceleration + 8 / r.position;
    result = control_flight(c, distance, time);
    result.time = time;
    [result.limit_speed, result.limit_acceleration] = deal(top, r.acceleration);
    tiledlayout(3, 1, TileSpacing="compact")
    nexttile
    plot(time, distance * ones(size(time)), "k--", time, result.position, LineWidth=1.5)
    ylabel("Position (m)")
    grid on
    nexttile
    plot(time, result.speed, LineWidth=1.5)
    yline(top, "r--")
    ylabel("Speed (m/s)")
    grid on
    nexttile
    plot(time, result.acceleration, LineWidth=1.5)
    yline([-1 1] * r.acceleration, "r--")
    xlabel("Time (s)")
    ylabel("Acceleration (m/s^2)")
    grid on
end
