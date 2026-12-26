function result = body_tilt(p)
%BODY_TILT Experiment 1 of docs/live/math_body.m: a roll moment and its opposite in hover, theory and model; p from body_data.
%   Fields: time, rate (rad/s), angle (rad), velocity (east and down, m/s), each with the theory (equations (3), (4)).
    final = 0.3;                        % rad, roll angle at the end
    pulse = 800 * p.dt0;                % s, a whole number of steps
    inertia = p.mass_properties.inertia_kg_m2(1, 1);
    alpha = final / pulse^2;            % rad/s^2
    time = 0:p.dt0:5 * pulse;
    weight = p.mass_properties.mass_kg * p.vehicle.gravity_m_s2;
    states = zeros(13, numel(time));
    x = [zeros(6, 1); 1; zeros(6, 1)];
    for n = 1:numel(time)
        states(:, n) = x;
        moment = inertia * alpha * ((n <= 800) - (n > 800 && n <= 1600));
        x = plant.rk4Step(x, [0; 0; -weight], [moment; 0; 0], p.dt0, p.vehicle);
    end
    angles = frames.quatToEuler(states(7:10, :));
    late = min(time, 2 * pulse);
    result = struct("time", time, "rate", states(11, :), "angle", angles(1, :), "velocity", states(5:6, :));
    result.rate_theory = alpha * (min(late, pulse) - max(late - pulse, 0));
    result.angle_theory = final - alpha * (2 * pulse - late).^2 / 2;
    first = time <= pulse;
    result.angle_theory(first) = alpha * time(first).^2 / 2;
    result.velocity_theory = p.vehicle.gravity_m_s2 * cumtrapz(time, [sin(result.angle_theory); 1 - cos(result.angle_theory)], 2);

    few = 1:200:numel(time);
    tiledlayout(1, 3, TileSpacing="compact")
    panel(result.rate_theory, result.rate, "Roll rate (rad/s)")
    panel(result.angle_theory, result.angle, "Roll angle (rad)")
    panel(result.velocity_theory, result.velocity, "Velocity (m/s)")
    legend("Sideways, theory", "Down, theory", "Model", Location="southoutside")

    function panel(theory, model, name)
        nexttile
        plot(time, theory, LineWidth=1.5)
        hold on
        plot(time(few), model(:, few), "ko", MarkerSize=4)
        xlabel("Time (s)")
        ylabel(name)
        grid on
    end
end
