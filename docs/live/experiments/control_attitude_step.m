function result = control_attitude_step(c)
%CONTROL_ATTITUDE_STEP Experiment 2 of docs/live/math_control.m: a small step of the roll angle, theory and program; c from control_data.
%   The body follows the rate setpoint with the lag (4). Fields: time (s), step, angle (program), theory (rad), reference (rad, (7)).
    r = control_results(c);
    g = c.gains;
    step = 0.05;
    dt = c.dt2;
    time = 0:dt:6 / r.attitude;
    result = struct("time", time, "step", step, "angle", zeros(size(time)));
    q = [1; 0; 0; 0];
    s = ctrl.attitudeControlInit(g);
    [~, s] = ctrl.attitudeControl(q, q, 0, s, g, dt);
    goal = frames.quatFromRotationVector([step; 0; 0]);
    [angle, rate] = deal(0);
    fade = exp(-r.rate * dt);
    for n = 1:numel(time)
        result.angle(n) = angle;
        [wanted, s] = ctrl.attitudeControl(frames.quatFromRotationVector([angle; 0; 0]), goal, 0, s, g, dt);
        angle = angle + wanted(1) * dt + (rate - wanted(1)) * (1 - fade) / r.rate;
        rate = wanted(1) + (rate - wanted(1)) * fade;
    end
    w = g.MC_REF_W_N;
    A = [0 1 0 0; -w^2 -2*w 0 0; 0 0 0 1; r.rate * [r.attitude, g.MC_REF_FF, -r.attitude, -1]];
    x = linear_step(A, [0; w^2 * step; 0; 0], time);
    result.theory = x(3, :);
    result.reference = x(1, :);
    few = unique(round(linspace(1, numel(time), 35)));
    clf
    plot(time, step * ones(size(time)), "k--", time, result.reference, "k:", time, result.theory, "-", time(few), result.angle(few), "o", ...
        LineWidth=1.5, MarkerSize=5)
    xlabel("Time (s)")
    ylabel("Roll angle (rad)")
    legend("Setpoint", "Reference model (7)", "Theory", "Program", Location="southeast")
    grid on
end
