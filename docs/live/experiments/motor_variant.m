function p = motor_variant(p, change)
%MOTOR_VARIANT The parameters p with another motor, propeller or battery, for docs/live/math_motor.m (issue #321).
%   p = motor_variant(p, speedConstant=..., resistance=..., ...) replaces the named values and computes the motor constant and the gains
%   again with propulsion.escMotorCalibration, as config/vehicle/rotor_params.m does. What is not named keeps its value. The files of
%   config/ do not change. Units: rpm/V, ohm, A, kg m^2, V, kg, N s^2/rad^2, m (torque per thrust), rad/s, s.
    arguments
        p (1, 1) struct
        change.speedConstant (1, 1) double {mustBePositive} = p.propulsion.motor.motor_kv_rpm_v
        change.resistance (1, 1) double {mustBePositive} = p.propulsion.motor.winding_resistance_ohm
        change.noLoadCurrent (1, 1) double {mustBeNonnegative} = p.propulsion.motor.no_load_current_a
        change.currentLimit (1, 1) double {mustBePositive} = p.propulsion.motor.esc_current_max_a
        change.inertia (1, 1) double {mustBePositive} = p.propulsion.motor.rotor_inertia_kg_m2
        change.voltage (1, 1) double {mustBePositive} = p.battery_params.bus_voltage_v
        change.mass (1, 1) double {mustBePositive} = p.mass_properties.mass_kg
        change.thrustCoefficient (1, 1) double {mustBePositive} = p.propulsion.motor_thrust_coeff_n_s2
        change.torquePerThrust (1, 1) double {mustBePositive} = p.propulsion.rotor_moment_coeff_nm_s2 / p.propulsion.motor_thrust_coeff_n_s2
        change.commandLimit (1, 1) double {mustBePositive} = p.propulsion.SIM_GZ_EC_MAX
        change.timeConstant (1, 1) double {mustBePositive} = p.propulsion.time_constant_up_s
    end
    p.mass_properties.mass_kg = change.mass;
    p.battery_params.bus_voltage_v = change.voltage;
    p.propulsion.motor_thrust_coeff_n_s2 = change.thrustCoefficient;
    p.propulsion.rotor_moment_coeff_nm_s2 = change.thrustCoefficient * change.torquePerThrust;
    p.propulsion.SIM_GZ_EC_MAX = change.commandLimit;
    p.propulsion.time_constant_down_s = p.propulsion.time_constant_down_s * change.timeConstant / p.propulsion.time_constant_up_s;
    p.propulsion.time_constant_up_s = change.timeConstant;
    data = p.propulsion.motor;
    data.motor_kv_rpm_v = change.speedConstant;
    data.winding_resistance_ohm = change.resistance;
    data.no_load_current_a = change.noLoadCurrent;
    data.rotor_inertia_kg_m2 = change.inertia;
    data.esc_current_max_a = change.currentLimit;
    data.esc_brake_current_max_a = change.currentLimit;
    p.propulsion.motor = propulsion.escMotorCalibration(data, p.propulsion.rotor_moment_coeff_nm_s2, hover_speed(p), ...
        change.timeConstant, change.voltage);
end
