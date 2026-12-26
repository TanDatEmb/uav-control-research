function result = control_rate_step(c)
%CONTROL_RATE_STEP Experiment 1 of docs/live/math_control.m: a small step of the roll rate, theory and program; c from control_data.
%   Fields: time (s), step, rate (program), theory (rad/s; equation (3) with the lag of the motors).
    r = control_results(c);
    g = c.gains;
    step = 0.05;
    time = 0:c.dt1:20 / r.rate;
    result = struct("time", time, "step", step, "rate", zeros(size(time)));
    s = ctrl.rateControlInit(g);
    [rate, request] = deal(0);
    follow = -expm1(-c.dt1 / c.taum);
    for n = 1:numel(time)
        result.rate(n) = rate;
        [torque, s] = ctrl.rateControl([step; 0; 0], [rate; 0; 0], [c.b * request; 0; 0], false, false(3, 1), false(3, 1), s, g, c.dt1);
        next = request + follow * (torque(1) - request);
        rate = rate + c.dt1 * c.b * (request + next) / 2;
        request = next;
    end
    A = [0, c.b, 0; -g.MC_ROLLRATE_P / c.taum, -(1 + g.MC_ROLLRATE_D * c.b) / c.taum, 1 / c.taum; -g.MC_ROLLRATE_I, 0, 0];
    x = linear_step(A, step * [0; g.MC_ROLLRATE_P / c.taum; g.MC_ROLLRATE_I], time);
    result.theory = x(1, :);
    few = unique(round(linspace(1, numel(time), 40)));
    clf
    plot(time, step * ones(size(time)), "k--", time, result.theory, "-", time(few), result.rate(few), "o", ...
        time, step * (1 - exp(-r.rate * time)), "k:", LineWidth=1.5, MarkerSize=5)
    xlabel("Time (s)")
    ylabel("Roll rate (rad/s)")
    legend("Setpoint", "Theory", "Program", "First-order lag (4)", Location="southeast")
    grid on
end
