function [shaft_ref_rad_s, motor_current_a, battery_current_a, winding_temperature_degc] = motorElectricalStep( ...
    omega_ref_rad_s, s, power, p_rotor, p_propulsion)
%MOTORELECTRICALSTEP Electrical part of every motor (model block motor_electrical, ADR-0006 D76).
%   [shaft_ref_rad_s, motor_current_a, battery_current_a, winding_temperature_degc] = propulsion.motorElectricalStep(
%       omega_ref_rad_s, s, power, p_rotor, p_propulsion)
%     omega_ref_rad_s  12x1 from propulsion.escStep
%     s                1x12 state of propulsion.rotorArrayStepInit (winding_temperature_degc read)
%     power            PowerBus bus, read by no level yet
%   All outputs are 12x1, NaN after rotor N = numel(p_rotor).
%   gzLag has no electrical model: the reference passes on to the shaft, currents are 0, the winding temperature is
%   the held state. Error ids: propulsion:input, propulsion:params.
    if p_propulsion.level.motor ~= propulsion.MotorModel.gzLag
        error("propulsion:params", "Only motor level gzLag exists (ADR-0005 D38).");
    end
    if p_propulsion.winding_inductance || p_propulsion.winding_temperature
        error("propulsion:params", "winding_inductance and winding_temperature are not implemented; both must be false.");
    end
    if ~isstruct(s) || ~isequal(size(s), [1 12]) || ~isfield(s, "winding_temperature_degc")
        error("propulsion:input", "s must be the 1x12 state of propulsion.rotorArrayStepInit.");
    end
    shaft_ref_rad_s = NaN(12, 1);
    motor_current_a = NaN(12, 1);
    battery_current_a = NaN(12, 1);
    winding_temperature_degc = NaN(12, 1);
    for i = 1:numel(p_rotor)
        shaft_ref_rad_s(i) = omega_ref_rad_s(i);
        motor_current_a(i) = 0;
        battery_current_a(i) = 0;
        winding_temperature_degc(i) = s(i).winding_temperature_degc;
    end
end
