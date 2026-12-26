function result = body_slide(p)
%BODY_SLIDE Experiment 4 of docs/live/math_body.m: sliding on the feet to rest, theory and model; p from body_data.
%   Fields: time, speed (m/s), theory (equation (13)).
    deceleration = p.contact.friction_coefficient * p.vehicle.gravity_m_s2;
    speed = 40 * p.contact.friction_regularization_speed_m_s;   % m/s, far above the smoothing speed
    time = 0:p.dt0:1.5 * speed / deceleration;
    x = plant.groundRestState(p.vehicle, p.contact);
    x(4) = speed;
    result = struct("time", time, "speed", zeros(size(time)), "theory", max(0, speed - deceleration * time));
    for n = 1:numel(time)
        result.speed(n) = x(4);
        x = plant.rk4Step(x, zeros(3, 1), zeros(3, 1), p.dt0, p.vehicle, p.contact);
    end

    few = unique(round(linspace(1, numel(time), 30)));
    clf
    plot(time, result.theory, "-", time(few), result.speed(few), "o", LineWidth=1.5, MarkerSize=5)
    xlabel("Time (s)")
    ylabel("Horizontal speed (m/s)")
    legend("Theory", "Model")
    grid on
end
