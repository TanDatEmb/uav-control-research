function result = body_free_rotation(p)
%BODY_FREE_ROTATION Experiment 2 of docs/live/math_body.m: rotation without a moment, equation (6); p from body_data.
%   Fields: time, rate (rad/s, body frame), momentum (world frame, over its initial magnitude), energy (over its initial value).
    inertia = p.mass_properties.inertia_kg_m2;
    time = 0:p.dt0:2;
    [result.rate, result.momentum] = deal(zeros(3, numel(time)));
    result.energy = zeros(size(time));
    result.time = time;
    x = [zeros(6, 1); 1; zeros(3, 1); 2; 1; 6];
    for n = 1:numel(time)
        rate = x(11:13);
        result.rate(:, n) = rate;
        result.momentum(:, n) = frames.rotateBodyToWorld(x(7:10), inertia * rate);
        result.energy(n) = rate.' * inertia * rate / 2;
        x = plant.rk4Step(x, zeros(3, 1), zeros(3, 1), p.dt0, p.vehicle);
    end
    result.momentum = result.momentum / norm(result.momentum(:, 1));
    result.energy = result.energy / result.energy(1);

    tiledlayout(1, 2, TileSpacing="compact")
    nexttile
    plot(time, result.rate, LineWidth=1.5)
    xlabel("Time (s)")
    ylabel("Angular velocity (rad/s)")
    legend("forward", "right", "down", Location="southoutside", Orientation="horizontal")
    grid on
    nexttile
    plot(time, result.momentum, LineWidth=1.5)
    xlabel("Time (s)")
    ylabel("Angular momentum (1)")
    ylim([-0.1 1.1])
    legend("north", "east", "down", Location="southoutside", Orientation="horizontal")
    grid on
end
