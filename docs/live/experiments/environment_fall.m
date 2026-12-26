function result = environment_fall(p)
%ENVIRONMENT_FALL Experiment 3 of docs/live/math_environment.m: free fall with drag, theory and model; p from environment_data.
%   Fields: time (s), speed, theory (m/s, equation (12)).
    r = environment_results(p);
    g = p.vehicle.gravity_m_s2;
    scale = r.fall / g;
    dt = scale / 1000;
    time = 0:dt:3 * scale;
    x = [zeros(6, 1); 1; zeros(6, 1)];
    result = struct("time", time, "speed", zeros(size(time)), "theory", r.fall * tanh(time / scale));
    for n = 1:numel(time)
        result.speed(n) = x(6);
        air = plant.rotorEnvironment(x, zeros(3, 1), r.density(0), 0);
        drag = aero.bodyDrag(air, p.body_aero_params);
        x = plant.rk4Step(x, drag.force_frd_n, drag.torque_frd_nm, dt, p.vehicle);
    end
    few = 1:150:numel(time);
    clf
    plot(time, result.theory, "-", time(few), result.speed(few), "o", LineWidth=1.5)
    hold on
    plot([0 scale], [0 r.fall], "k:", LineWidth=1.3)
    yline(r.fall, "k--")
    xlabel("Time (s)")
    ylabel("Speed of the fall (m/s)")
    legend("Theory (12)", "Model", "Without drag", "Final speed (11)", Location="southeast")
    grid on
end
