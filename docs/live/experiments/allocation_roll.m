function result = allocation_roll(p)
%ALLOCATION_ROLL Experiment 1 of docs/live/math_allocation.m: a growing roll request at the hover command, theory (7) and program.
%   Fields: request, motors (4xN), roll, thrust (delivered), roll_theory, thrust_theory.
    r = allocation_results(p);
    c = min(max(r.hover, 0), 1);
    request = linspace(0, 1 / r.a_r, 21);
    [result.motors, result.roll, result.thrust] = deal(zeros(4, numel(request)), zeros(size(request)), zeros(size(request)));
    for n = 1:numel(request)
        [result.motors(:, n), status] = alloc.allocate([request(n); 0; 0], [0; 0; -c], p.M, p.alloc);
        result.roll(n) = request(n) - status.unallocated_torque(1);
        result.thrust(n) = c + status.unallocated_thrust(3);
    end
    result.request = request;
    result.roll_theory = min(request, min(c, 1 / 2) / r.a_r);
    result.thrust_theory = min(c, 1 - r.a_r * result.roll_theory);
    side = [1; -1] * r.a_r * result.roll_theory + result.thrust_theory;

    tiledlayout(1, 2, TileSpacing="compact")
    nexttile
    plot(request, side, "-", LineWidth=1.5)
    hold on
    plot(request, result.motors([2 1], :), "ko", MarkerSize=4)
    xlabel("Roll request r (1)")
    ylabel("Motor command u (1)")
    legend("Left motors, theory", "Right motors, theory", "Program", Location="southoutside")
    grid on
    nexttile
    plot(request, result.roll_theory, "-", request, result.thrust_theory, "-", LineWidth=1.5)
    hold on
    plot(request, [result.roll; result.thrust], "ko", MarkerSize=4)
    xlabel("Roll request r (1)")
    ylabel("Delivered (1)")
    legend("Roll, theory (7)", "Thrust, theory (7)", "Program", Location="southoutside")
    grid on
end
