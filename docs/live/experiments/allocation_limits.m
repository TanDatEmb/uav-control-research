function result = allocation_limits(p)
%ALLOCATION_LIMITS Experiment 2 of docs/live/math_allocation.m: largest roll and yaw at every thrust, theory (7), (8) and program.
%   Fields: thrust, roll, yaw (delivered), roll_theory, yaw_theory.
    r = allocation_results(p);
    limit = @(c) min(c, 1 / 2) / r.a_r;
    limitYaw = @(c) min(min(c, 1 / 2), 1 + r.margin - c);
    thrust = linspace(0, 1, 21);
    result = struct("thrust", thrust, "roll", zeros(size(thrust)), "yaw", zeros(size(thrust)), ...
        "roll_theory", limit(thrust), "yaw_theory", limitYaw(thrust));
    request = 3 / r.a_r;   % beyond the limit for every geometry
    for n = 1:numel(thrust)
        [~, status] = alloc.allocate([request; 0; 0], [0; 0; -thrust(n)], p.M, p.alloc);
        result.roll(n) = request - status.unallocated_torque(1);
        [~, status] = alloc.allocate([0; 0; 3], [0; 0; -thrust(n)], p.M, p.alloc);
        result.yaw(n) = 3 - status.unallocated_torque(3);
    end
    fine = linspace(0, 1, 201);
    clf
    plot(fine, limit(fine), "-", fine, limitYaw(fine), "-", thrust, result.roll, "o", thrust, result.yaw, "s", LineWidth=1.5)
    xline(r.hover, "k:", "hover", LineWidth=1.2, LabelOrientation="horizontal", LabelVerticalAlignment="bottom")
    xlabel("Thrust request c (1)")
    ylabel("Largest delivered request (1)")
    legend("Roll, theory (7)", "Yaw, theory (8)", "Roll, program", "Yaw, program", Location="northwest")
    grid on
end
