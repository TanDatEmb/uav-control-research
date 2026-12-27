function result = motor_large_step(p)
%MOTOR_LARGE_STEP Experiment 3 of docs/live/math_motor.m: a step beyond the linear range, theory and model; p from motor_data.
%   The step is four times the largest linear step (16), or less where the command, the voltage or the current ends, and is taken back.
%   Fields: time, command, lag, dc (speed, rad/s), current (A), slope (rad/s^2, equation (15) at the start of the step), linear_step (rad/s, (16)).
    r = motor_results(p);
    m = p.propulsion.motor;
    speed = p.motor_operating_speed_rad_s;
    step = min(4 * r.linear_step, 0.95 * (min(p.propulsion.SIM_GZ_EC_MAX, r.omega_top) - speed));
    rise = min(p.propulsion.time_constant_up_s, r.tau0) + step / r.acceleration;   % s, linear part plus limited part
    time = 0:p.dt0:14 * rise;
    command = speed + step * (time >= rise & time < 7 * rise);
    settled = one_rotor(p, true, speed * ones(size(time)), speed);
    lag = one_rotor(p, false, command, speed);
    dc = one_rotor(p, true, command, speed, settled.state);
    result = struct("time", time, "command", command, "lag", lag.speed, "dc", dc.speed, "current", dc.current, "slope", r.acceleration, "linear_step", r.linear_step);

    tiledlayout(2, 1, TileSpacing="compact")
    nexttile
    plot(time, command, "k:", time, dc.speed, "-", time, lag.speed, "-.", rise + [0, step / r.acceleration], speed + [0, step], "r--", LineWidth=1.5)
    ylabel("Speed \omega (rad/s)")
    legend("Command", "Full equations", "Simple lag", "Largest acceleration (15)", Location="northeast")
    grid on
    nexttile
    plot(time, dc.current, "-", LineWidth=1.5)
    yline([-m.esc_brake_current_max_a, m.esc_current_max_a], "r--")
    ylim(1.15 * [-m.esc_brake_current_max_a, m.esc_current_max_a])
    xlabel("Time (s)")
    ylabel("Motor current i_m (A)")
    grid on
end
