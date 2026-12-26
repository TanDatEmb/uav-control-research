function result = body_fall(p)
%BODY_FALL Experiment 3 of docs/live/math_body.m: a fall onto the feet, theory and model; p from body_data.
%   Fields: time, depth of the feet (m, below the ground), force (over the weight), each with the theory (equation (8), one mass).
    r = body_results(p);
    c = p.contact;
    n = size(c.contact_pos_frd_m, 2);
    m = p.mass_properties.mass_kg;
    g = p.vehicle.gravity_m_s2;
    height = 20 * r.d_rest;
    time = 0:p.dt0:sqrt(2 * height / g) + 12 / (r.omega_c * min(1, 2 * max(r.zeta, 0.1)));
    x = plant.groundRestState(p.vehicle, c);
    rest = x(3) - r.d_rest;
    x(3) = rest - height;
    [depth, force] = deal(zeros(size(time)));
    for i = 1:numel(time)
        push = plant.contactWrench(x, c);
        depth(i) = x(3) - rest;
        force(i) = -push(3) / r.weight;
        x = plant.rk4Step(x, zeros(3, 1), zeros(3, 1), p.dt0, p.vehicle, c);
    end
    motion = ode45(@(~, y) [y(2); g - ground(y(1), y(2)) / m], [0 time(end)], [-height; 0], ...
        odeset("RelTol", 1e-9, "AbsTol", 1e-12, "MaxStep", 1 / (50 * r.omega_c)));
    y = deval(motion, time);
    result = struct("time", time, "depth", depth, "force", force, "depth_theory", y(1, :), ...
        "force_theory", arrayfun(@ground, y(1, :), y(2, :)) / r.weight);

    few = unique(round(linspace(1, numel(time), 40)));
    tiledlayout(1, 2, TileSpacing="compact")
    nexttile
    plot(1000 * time, -1000 * result.depth_theory, "-", 1000 * time(few), -1000 * depth(few), "o", LineWidth=1.5, MarkerSize=4)
    xlabel("Time (ms)")
    ylabel("Height of the feet (mm)")
    legend("Theory", "Model")
    grid on
    nexttile
    plot(1000 * time, result.force_theory, "-", 1000 * time(few), force(few), "o", LineWidth=1.5, MarkerSize=4)
    yline(1 + sqrt(1 + 2 * height / r.d_rest), "k--")
    xlabel("Time (ms)")
    ylabel("Ground force/weight (1)")
    grid on

    function total = ground(d, speed)
        u = min(max(d / c.damping_ramp_depth_m, 0), 1);
        total = n * (d > 0) * max(0, c.stiffness_n_m * d + c.damping_n_s_m * u^2 * (3 - 2 * u) * speed);
    end
end
