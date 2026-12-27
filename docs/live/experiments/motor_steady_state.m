function result = motor_steady_state(p)
%MOTOR_STEADY_STATE Experiment 1 of docs/live/math_motor.m: duty and current at constant speed, theory and model; p from motor_data.
%   One rotor of the model settles from the operating speed at nine speeds up to the limit of the command, the voltage or the current.
%   Fields: speed, duty, duty_theory, current, current_theory (equations (7) and (8)).
    r = motor_results(p);
    m = p.propulsion.motor;
    speeds = linspace(0.2, 1, 9) * min(p.propulsion.SIM_GZ_EC_MAX, r.omega_top);
    current = @(w) p.propulsion.rotor_moment_coeff_nm_s2 * w.^2 / r.K + m.no_load_current_a;
    duty = @(w) (r.K * w + m.winding_resistance_ohm * current(w)) / p.battery_params.bus_voltage_v;
    result = struct("speed", speeds, "duty", zeros(size(speeds)), "current", zeros(size(speeds)), ...
        "duty_theory", duty(speeds), "current_theory", current(speeds));
    steps = round(60 * max(p.propulsion.time_constant_up_s, r.tau0) / p.dt0);
    for n = 1:numel(speeds)
        run = one_rotor(p, true, speeds(n) * ones(1, steps), p.motor_operating_speed_rad_s);
        result.duty(n) = run.duty(end);
        result.current(n) = run.current(end);
    end

    fine = linspace(0, r.omega_top, 200);
    tiledlayout(1, 2, TileSpacing="compact")
    nexttile
    plot(fine, duty(fine), "-", speeds, result.duty, "o", LineWidth=1.5)
    yline(1, "r--")
    ylim([0 1.1])
    xlabel("Speed \omega (rad/s)")
    ylabel("Duty d (1)")
    legend("Theory", "Model", Location="northwest")
    grid on
    nexttile
    plot(fine, current(fine), "-", speeds, result.current, "o", LineWidth=1.5)
    yline(m.esc_current_max_a, "r--")
    xlabel("Speed \omega (rad/s)")
    ylabel("Motor current i_m (A)")
    grid on
end
