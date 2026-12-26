function result = motor_steady_state(p)
%MOTOR_STEADY_STATE Experiment 1 of docs/live/math_motor.m: duty and current at constant speed, theory and model.
%   result = motor_steady_state(p) lets one rotor of the model (motor level dcMotor) settle from hover at nine speeds up to the limit of the command or of the voltage and
%   compares its duty and motor current with equations (6) and (7) of the page. Fields: speed, duty, duty_theory, current, current_theory.
    speeds = linspace(0.2, 1, 9) * min(p.propulsion.SIM_GZ_EC_MAX, motor_top_speed(p));
    m = p.propulsion.motor;
    voltage = p.battery_params.bus_voltage_v;
    current = p.propulsion.rotor_moment_coeff_nm_s2 * speeds.^2 / m.torque_constant_nm_a + m.no_load_current_a;
    result = struct("speed", speeds, "duty", zeros(size(speeds)), "current", zeros(size(speeds)), ...
        "duty_theory", (m.torque_constant_nm_a * speeds + m.winding_resistance_ohm * current) / voltage, "current_theory", current);
    steps = round(60 * p.propulsion.time_constant_up_s / p.dt0);
    for n = 1:numel(speeds)
        run = one_rotor(p, true, speeds(n) * ones(1, steps), hover_speed(p));
        result.duty(n) = run.duty(end);
        result.current(n) = run.current(end);
    end

    tiledlayout(1, 2, TileSpacing="compact")
    nexttile
    plot(speeds, result.duty_theory, "-", speeds, result.duty, "o", LineWidth=1.5)
    xlabel("Rotor speed \omega (rad/s)")
    ylabel("Duty d (1)")
    legend("Theory", "Model", Location="northwest")
    grid on
    nexttile
    plot(speeds, result.current_theory, "-", speeds, result.current, "o", LineWidth=1.5)
    xlabel("Rotor speed \omega (rad/s)")
    ylabel("Motor current i (A)")
    grid on
end
