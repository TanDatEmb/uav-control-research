function result = motor_small_step(p)
%MOTOR_SMALL_STEP Experiment 2 of docs/live/math_motor.m: a step inside the linear range, theory and model; p from motor_data.
%   The step is one percent of the operating speed, or half of the largest linear step (16) if that is smaller.
%   Fields: time (s, from the step), step, lag, dc, theory (rad/s above the operating speed; theory from equation (14)).
    r = motor_results(p);
    speed = p.motor_operating_speed_rad_s;
    tau = p.propulsion.time_constant_up_s;
    step = min(0.01 * speed, r.linear_step / 2);
    time = 0:p.dt0:12 * min(tau, r.tau0);
    settled = one_rotor(p, true, speed * ones(size(time)), speed);
    lag = one_rotor(p, false, (speed + step) * ones(size(time)), speed);
    dc = one_rotor(p, true, (speed + step) * ones(size(time)), speed, settled.state);
    result = struct("time", time, "step", step, "lag", lag.speed - speed, "dc", dc.speed - speed, ...
        "theory", step * (1 - speed_error(time / tau, r.ratio)));

    clf
    plot(1000 * time, step * ones(size(time)), "k:", 1000 * time, result.theory, "-", 1000 * time, result.dc, "--", ...
        1000 * time, result.lag, "-.", LineWidth=1.7)
    xlabel("Time after the step (ms)")
    ylabel("Speed change (rad/s)")
    legend("Command", "Theory (14)", "Model, full equations", "Model, simple lag", Location="southeast")
    grid on
end
