function [shaft_ref_rad_s, motor_current_a, battery_current_a, winding_temperature_degc, s] = motorElectricalStep( ...
    omega_ref_rad_s, esc_duty, rotor_speed_rad_s, s, power, p_rotor, p_propulsion)
%MOTORELECTRICALSTEP Electrical part of every motor (model block motor_electrical, ADR-0006 D76).
%   [shaft_ref_rad_s, motor_current_a, battery_current_a, winding_temperature_degc, s] = propulsion.motorElectricalStep(
%       omega_ref_rad_s, esc_duty, rotor_speed_rad_s, s, power, p_rotor, p_propulsion)
%     omega_ref_rad_s, esc_duty  12x1 from propulsion.escStep (duty read by dcMotor only)
%     rotor_speed_rad_s          12x1, rotor speeds at the start of the step (dcMotor only)
%     s                          1x12 state of propulsion.rotorArrayStepInit (winding_temperature_degc read; returned unchanged)
%     power                      PowerBus bus (dcMotor: bus_voltage_v)
%   All outputs are 12x1, NaN after rotor N = numel(p_rotor).
%   The reference passes on to the shaft and the winding temperature is the held state at both levels.
%     gzLag    no electrical model: currents are 0
%     dcMotor  currents of propulsion.dcMotorCurrent at the start-of-step speed; reference 0 means a coasting ESC
%   Error ids: propulsion:input, propulsion:params.
    dcMotor = p_propulsion.level.motor == propulsion.MotorModel.dcMotor;
    if ~dcMotor && p_propulsion.level.motor ~= propulsion.MotorModel.gzLag
        error("propulsion:params", "This motor level is not implemented (ADR-0005 D38).");
    end
    if p_propulsion.winding_inductance || p_propulsion.winding_temperature
        error("propulsion:params", "winding_inductance and winding_temperature are not implemented; both must be false.");
    end
    if ~isstruct(s) || ~isequal(size(s), [1 12]) || ~isfield(s, "winding_temperature_degc")
        error("propulsion:input", "s must be the 1x12 state of propulsion.rotorArrayStepInit.");
    end
    if dcMotor
        checkMotorInputs(p_propulsion, power, rotor_speed_rad_s, numel(p_rotor));
        checkRotorSlots(omega_ref_rad_s, numel(p_rotor));
        checkDuty(esc_duty, numel(p_rotor));
    end
    shaft_ref_rad_s = NaN(12, 1);
    motor_current_a = NaN(12, 1);
    battery_current_a = NaN(12, 1);
    winding_temperature_degc = NaN(12, 1);
    for i = 1:numel(p_rotor)
        shaft_ref_rad_s(i) = omega_ref_rad_s(i);
        motor_current_a(i) = 0;
        battery_current_a(i) = 0;
        if dcMotor
            [motor_current_a(i), battery_current_a(i)] = propulsion.dcMotorCurrent(esc_duty(i), omega_ref_rad_s(i) == 0, ...
                power.bus_voltage_v, rotor_speed_rad_s(i), p_propulsion.motor);
        end
        winding_temperature_degc(i) = s(i).winding_temperature_degc;
    end
end
