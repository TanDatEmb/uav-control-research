function [omega_ref_rad_s, esc_duty, s] = escStep(command_rad_s, rotor_speed_rad_s, s, power, p_rotor, p_propulsion, dt)
%ESCSTEP ESC of every rotor: speed command to speed reference and duty (model block esc, ADR-0006 D76).
%   [omega_ref_rad_s, esc_duty, s] = propulsion.escStep(command_rad_s, rotor_speed_rad_s, s, power, p_rotor, p_propulsion, dt)
%     command_rad_s      speed commands, slots 1..N read (actuator_outputs.output, 16x1), N = numel(p_rotor) <= 12
%     rotor_speed_rad_s  12x1, rotor speeds at the start of the step (read by governor only)
%     s                  1x12 state of propulsion.rotorArrayStepInit (governor: esc_integrator read and updated)
%     power              PowerBus bus (governor: bus_voltage_v);  dt  s, > 0 (governor)
%   omega_ref_rad_s and esc_duty are 12x1, NaN after rotor N.
%     passThrough  reference = command, not clamped; duty 0 (no electrical model)
%     governor     reference = command limited to [0, SIM_GZ_EC_MAX * omega_max_scale], duty from
%                  propulsion.escGovernorStep; reference 0 means that the ESC coasts, which the motor stages read from it
%   Error ids: propulsion:input, propulsion:params.
    checkRotorParameters(p_rotor, p_propulsion);
    if ~isa(command_rad_s, "double") || ~isreal(command_rad_s) || ~isequal(size(command_rad_s), [16 1]) ...
            || ~all(isfinite(command_rad_s(1:numel(p_rotor))))
        error("propulsion:input", "The command must be a real 16x1 double, finite in the first numel(p_rotor) slots.");
    end
    governor = p_propulsion.level.esc == propulsion.EscModel.governor;
    if ~governor && p_propulsion.level.esc ~= propulsion.EscModel.passThrough
        error("propulsion:params", "This ESC level is not implemented (ADR-0005 D38).");
    end
    if governor
        checkMotorInputs(p_propulsion, power, rotor_speed_rad_s, numel(p_rotor));
        if ~isstruct(s) || ~isequal(size(s), [1 12]) || ~isfield(s, "esc_integrator")
            error("propulsion:input", "s must be the 1x12 state of propulsion.rotorArrayStepInit.");
        end
        if ~isa(dt, "double") || ~isscalar(dt) || ~isreal(dt) || ~isfinite(dt) || dt <= 0
            error("propulsion:input", "dt must be a finite positive double scalar.");
        end
        integrators = NaN(12, 1);
        for i = 1:numel(p_rotor)
            integrators(i) = s(i).esc_integrator;
        end
        checkRotorSlots(integrators, numel(p_rotor));   % min and max in the governor would hide a NaN
    end
    omega_ref_rad_s = NaN(12, 1);
    esc_duty = NaN(12, 1);
    for i = 1:numel(p_rotor)
        if governor
            omegaMax = p_propulsion.SIM_GZ_EC_MAX * p_rotor(i).omega_max_scale;
            omega_ref_rad_s(i) = min(max(command_rad_s(i), 0), omegaMax);
            [esc_duty(i), ~, s(i).esc_integrator] = propulsion.escGovernorStep(command_rad_s(i), rotor_speed_rad_s(i), ...
                s(i).esc_integrator, power.bus_voltage_v, omegaMax, p_propulsion.rotor_moment_coeff_nm_s2, ...
                p_propulsion.motor, dt);
        else
            omega_ref_rad_s(i) = command_rad_s(i);
            esc_duty(i) = 0;
        end
    end
end
