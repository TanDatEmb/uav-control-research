function result = motor_small_step(p, step)
%MOTOR_SMALL_STEP Experiment 2 of docs/live/math_motor.m: answer to a small speed step around hover, theory and model.
%   result = motor_small_step(p, step) raises the speed command of one rotor from hover by the share step. The two levels of the
%   model stand next to the solution of the linear equations (10) and (11) of the page. Fields: time (s, from the step), lag, dc, theory
%   (rad/s above hover).
    m = p.propulsion.motor;
    voltage = p.battery_params.bus_voltage_v;
    hover = hover_speed(p);
    time = 0:p.dt0:12 * p.propulsion.time_constant_up_s;
    command = hover * (1 + step) * ones(size(time));

    % Linear loop: state [speed error; integrator], equations (10) and (11)
    gain = m.torque_constant_nm_a * voltage / m.winding_resistance_ohm;
    damping = m.torque_constant_nm_a^2 / m.winding_resistance_ohm + 2 * p.propulsion.rotor_moment_coeff_nm_s2 * hover;
    A = [-(damping + gain * m.governor_kp) / m.rotor_inertia_kg_m2, -gain / m.rotor_inertia_kg_m2; m.governor_ki, 0];
    transition = expm(A * p.dt0);
    state = [step * hover; 0];
    theory = zeros(size(time));
    for n = 1:numel(time)
        theory(n) = step * hover - state(1);
        state = transition * state;
    end

    settled = one_rotor(p, true, hover * ones(1, numel(time)), hover);
    lag = one_rotor(p, false, command, hover);
    dc = one_rotor(p, true, command, hover, settled.state);
    result = struct("time", time, "lag", lag.speed - hover, "dc", dc.speed - hover, "theory", theory);

    clf
    plot(1000 * time, step * hover * ones(size(time)), "k:", 1000 * time, theory, "-", 1000 * time, result.dc, "--", ...
        1000 * time, result.lag, "-.", LineWidth=1.7)
    xlabel("Time after the step (ms)")
    ylabel("Speed above hover (rad/s)")
    legend("Command", "Linear theory", "Model, dcMotor (L1)", "Model, gzLag (L0)", Location="southeast")
    grid on
end
