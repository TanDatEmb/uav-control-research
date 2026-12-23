function [motor_current_a, battery_current_a] = dcMotorCurrent(duty, coasting, bus_voltage_v, omega_rad_s, motor)
%DCMOTORCURRENT Motor and battery current of one rotor, level dcMotor (issue #86, docs/PLANT_ARCHITECTURE.md 7.3 L1).
%   [motor_current_a, battery_current_a] = propulsion.dcMotorCurrent(duty, coasting, bus_voltage_v, omega_rad_s, motor)
%     duty, coasting  from propulsion.escGovernorStep;  bus_voltage_v  V_bus;  omega_rad_s  >= 0
%     motor           from propulsion.escMotorCalibration
%   Quasi-static winding: i_m = (d V_bus - K_e omega) / R_m; without esc_braking i_m >= 0; coasting i_m = 0.
%   Lossless ESC: battery current d i_m (d V_bus i_m = V_bus i_bat), negative while braking (energy goes back to the bus).
%   Code generation compatible. The caller checks the inputs, as for propulsion.rotorStep. Not wired in yet.
    if coasting
        motor_current_a = 0;
    else
        motor_current_a = (duty * bus_voltage_v - motor.torque_constant_nm_a * omega_rad_s) / motor.winding_resistance_ohm;
        if ~motor.esc_braking
            motor_current_a = max(0, motor_current_a);
        end
    end
    battery_current_a = duty * motor_current_a;
end
