function speed = motor_top_speed(p)
%MOTOR_TOP_SPEED Highest steady speed (rad/s) at the bus voltage: duty one in equation (7) of docs/live/math_motor.m, equation (8).
    m = p.propulsion.motor;
    a = m.winding_resistance_ohm * p.propulsion.rotor_moment_coeff_nm_s2 / m.torque_constant_nm_a;
    voltage = p.battery_params.bus_voltage_v - m.winding_resistance_ohm * m.no_load_current_a;
    speed = (-m.torque_constant_nm_a + sqrt(m.torque_constant_nm_a^2 + 4 * a * voltage)) / (2 * a);
end
