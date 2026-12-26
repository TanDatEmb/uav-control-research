function result = control_position_step(c)
%CONTROL_POSITION_STEP Experiment 3 of docs/live/math_control.m: a small step of the position, theory and program; c from control_data.
%   Fields: time (s), step, position (program), theory (m; equations (9) and (10)).
    r = control_results(c);
    g = c.gains;
    step = 0.05 * min(r.acceleration / (g.MPC_XY_VEL_P_ACC * r.position), g.MPC_XY_VEL_MAX / r.position);   % far inside the limits
    time = 0:c.dt3:12 / r.position;
    run = control_flight(c, step, time);
    filter = 2 * pi * g.MPC_VELD_LP;   % rad/s
    row = [-g.MPC_XY_VEL_P_ACC * r.position, -g.MPC_XY_VEL_P_ACC, 1, -g.MPC_XY_VEL_D_ACC];   % acceleration from [p; v; z; a_f]
    A = [0 1 0 0; row; -g.MPC_XY_VEL_I_ACC * [r.position 1 0 0]; filter * (row - [0 0 0 1])];
    B = step * r.position * [0; g.MPC_XY_VEL_P_ACC; g.MPC_XY_VEL_I_ACC; filter * g.MPC_XY_VEL_P_ACC];
    x = linear_step(A, B, time);
    result = struct("time", time, "step", step, "position", run.position, "theory", x(1, :));
    few = unique(round(linspace(1, numel(time), 40)));
    clf
    plot(time, step * ones(size(time)), "k--", time, result.theory, "-", time(few), result.position(few), "o", LineWidth=1.5, MarkerSize=5)
    xlabel("Time (s)")
    ylabel("Position (m)")
    legend("Setpoint", "Theory", "Program", Location="southeast")
    grid on
end
