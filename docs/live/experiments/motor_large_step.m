function result = motor_large_step(p, step)
%MOTOR_LARGE_STEP Experiment 3 of docs/live/math_motor.m: a large step up and down with the current limits, theory and model.
%   result = motor_large_step(p, step) raises the speed command of one rotor from hover by the share step and takes it back.
%   Fields: time, command, lag, dc (speed, rad/s), current (A), slope (rad/s^2, equation (12) at the start of the step).
    m = p.propulsion.motor;
    hover = hover_speed(p);
    tau = p.propulsion.time_constant_up_s;
    start = 2 * tau;
    back = 16 * tau;
    time = 0:p.dt0:36 * tau;
    command = hover * (1 + step * (time >= start & time < back));
    settled = one_rotor(p, true, hover * ones(1, numel(time)), hover);
    lag = one_rotor(p, false, command, hover);
    dc = one_rotor(p, true, command, hover, settled.state);
    slope = (m.torque_constant_nm_a * (m.esc_current_max_a - m.no_load_current_a) ...
        - p.propulsion.rotor_moment_coeff_nm_s2 * hover^2) / m.rotor_inertia_kg_m2;
    result = struct("time", time, "command", command, "lag", lag.speed, "dc", dc.speed, "current", dc.current, "slope", slope);

    line = start + [0, step * hover / slope];
    tiledlayout(2, 1, TileSpacing="compact")
    nexttile
    plot(time, command, "k:", time, dc.speed, "-", time, lag.speed, "-.", line, hover * [1, 1 + step], "r--", LineWidth=1.5)
    ylabel("Rotor speed \omega (rad/s)")
    legend("Command", "dcMotor (L1)", "gzLag (L0)", "Largest acceleration, theory", Location="northeast")
    grid on
    nexttile
    plot(time, dc.current, "-", LineWidth=1.5)
    yline([-m.esc_brake_current_max_a, m.esc_current_max_a], "r--")
    ylim(1.15 * [-m.esc_brake_current_max_a, m.esc_current_max_a])
    xlabel("Time (s)")
    ylabel("Motor current i (A)")
    grid on
end
