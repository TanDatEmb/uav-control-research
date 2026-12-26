function result = motor_character(varargin)
%MOTOR_CHARACTER Quantities that follow from the parameters by the equations of docs/live/math_motor.m, one column per motor.
%   result = motor_character(p) or motor_character(p, other, ...), each a parameter struct (home_setup, motor_variant).
    names = ["Hover speed (rad/s)"; "Current in hover (A)"; "Duty in hover (1)"; "Highest speed at this voltage (rad/s)"; ...
        "Highest speed command (rad/s)"; "Own time constant (ms)"; "Wanted time constant (ms)"; "Gain k_p (s/rad)"; ...
        "Largest acceleration in hover (rad/s²)"];
    result = table(categorical(names), VariableNames="Quantity");
    for n = 1:nargin
        p = varargin{n};
        m = p.propulsion.motor;
        K = m.torque_constant_nm_a;
        R = m.winding_resistance_ohm;
        load = p.propulsion.rotor_moment_coeff_nm_s2;
        hover = hover_speed(p);
        current = load * hover^2 / K + m.no_load_current_a;
        values = [hover; current; (K * hover + R * current) / p.battery_params.bus_voltage_v; motor_top_speed(p); ...
            p.propulsion.SIM_GZ_EC_MAX; 1000 * m.rotor_inertia_kg_m2 / (K^2 / R + 2 * load * hover); ...
            1000 * p.propulsion.time_constant_up_s; m.governor_kp; (K * (m.esc_current_max_a - current)) / m.rotor_inertia_kg_m2];
        result.("Motor " + n) = categorical(compose("%.4g", values));
    end
end
