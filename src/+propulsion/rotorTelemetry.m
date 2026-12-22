function rotor_telemetry = rotorTelemetry(rotor_speed_rad_s, rotor_thrust_n, motor_current_a, battery_current_a, ...
    esc_duty, winding_temperature_degc, propeller_model_valid)
%ROTORTELEMETRY Pack the outputs of the rotor stages into the RotorTelemetry bus (model block telemetry). Observation only.
    % Field by field: faster than struct(...), and this runs at every plant step.
    rotor_telemetry.rotor_speed_rad_s = rotor_speed_rad_s;
    rotor_telemetry.rotor_thrust_n = rotor_thrust_n;
    rotor_telemetry.motor_current_a = motor_current_a;
    rotor_telemetry.battery_current_a = battery_current_a;
    rotor_telemetry.esc_duty = esc_duty;
    rotor_telemetry.winding_temperature_degc = winding_temperature_degc;
    rotor_telemetry.propeller_model_valid = propeller_model_valid;
end
