function [omega_ref_rad_s, esc_duty] = escStep(command_rad_s, p_rotor, p_propulsion)
%ESCSTEP ESC of every rotor: speed command to speed reference (model block esc, ADR-0006 D76).
%   [omega_ref_rad_s, esc_duty] = propulsion.escStep(command_rad_s, p_rotor, p_propulsion)
%     command_rad_s    speed commands, slots 1..N read (actuator_outputs.output, 16x1), N = numel(p_rotor) <= 12
%   omega_ref_rad_s and esc_duty are 12x1, NaN after rotor N.
%   passThrough: reference = command, not clamped; duty 0 (no electrical model). Error ids: propulsion:input, propulsion:params.
    checkRotorParameters(p_rotor, p_propulsion);
    if ~isa(command_rad_s, "double") || ~isreal(command_rad_s) || ~isequal(size(command_rad_s), [16 1]) ...
            || ~all(isfinite(command_rad_s(1:numel(p_rotor))))
        error("propulsion:input", "The command must be a real 16x1 double, finite in the first numel(p_rotor) slots.");
    end
    if p_propulsion.level.esc ~= propulsion.EscModel.passThrough
        error("propulsion:params", "Only ESC level passThrough exists (ADR-0005 D38).");
    end
    omega_ref_rad_s = NaN(12, 1);
    esc_duty = NaN(12, 1);
    for i = 1:numel(p_rotor)
        omega_ref_rad_s(i) = command_rad_s(i);
        esc_duty(i) = 0;
    end
end
