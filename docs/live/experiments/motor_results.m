function r = motor_results(p)
%MOTOR_RESULTS Quantities of docs/live/math_motor.m computed from its equations, p from motor_data. Never calls the model.
%   Fields: K, i_s, d_s (at the operating speed), omega_top (9, with the bound of the current), tau0 (12), ratio tau/tau0, kp, ki (13), overshoot (14, share of the step),
%   acceleration (15), linear_step (16).
    m = p.propulsion.motor;
    r.K = 60 / (2 * pi * m.motor_kv_rpm_v);
    R = m.winding_resistance_ohm;
    V = p.battery_params.bus_voltage_v;
    J = m.rotor_inertia_kg_m2;
    load = p.propulsion.rotor_moment_coeff_nm_s2;
    speed = p.motor_operating_speed_rad_s;
    tau = p.propulsion.time_constant_up_s;
    r.i_s = load * speed^2 / r.K + m.no_load_current_a;
    r.d_s = (r.K * speed + R * r.i_s) / V;
    c = R * load / r.K;
    r.omega_voltage = (-r.K + sqrt(r.K^2 + 4 * c * max(0, V - R * m.no_load_current_a))) / (2 * c);
    r.omega_current = sqrt(max(0, r.K * (m.esc_current_max_a - m.no_load_current_a) / load));
    r.omega_top = min(r.omega_voltage, r.omega_current);
    r.tau0 = J / (r.K^2 / R + 2 * load * speed);
    r.ratio = tau / r.tau0;
    r.kp = max(0, R * J / (r.K * V) * (1 / tau - 1 / r.tau0));
    r.ki = r.kp / (5 * tau);
    r.overshoot = max(0, max(1 - speed_error(linspace(0, 60, 6001), r.ratio)) - 1);
    r.acceleration = r.K * (min(m.esc_current_max_a, (V - r.K * speed) / R) - r.i_s) / J;
    r.linear_step = r.acceleration * min(tau, r.tau0);
end
