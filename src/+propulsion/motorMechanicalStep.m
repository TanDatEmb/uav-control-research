function [rotor_speed_rad_s, s] = motorMechanicalStep(shaft_ref_rad_s, s, p_rotor, p_propulsion, dt)
%MOTORMECHANICALSTEP Shaft speed of every motor (model block motor_mechanical, ADR-0006 D76).
%   [rotor_speed_rad_s, s] = propulsion.motorMechanicalStep(shaft_ref_rad_s, s, p_rotor, p_propulsion, dt)
%     shaft_ref_rad_s  12x1 from propulsion.motorElectricalStep
%     s                1x12 state of propulsion.rotorArrayStepInit (omega_rad_s read and updated), slots after N unchanged
%     dt               s, > 0
%   rotor_speed_rad_s: 12x1, NaN after rotor N = numel(p_rotor).
%   gzLag: omega = ref + (omega - ref) exp(-dt/tau), tau = tau_up if ref > omega else tau_down, times
%   time_constant_scale; then clamped to [0, SIM_GZ_EC_MAX * omega_max_scale] (the formula of propulsion.motorStep).
%   Error ids: propulsion:input, propulsion:params.
    if p_propulsion.level.motor ~= propulsion.MotorModel.gzLag
        error("propulsion:params", "Only motor level gzLag exists (ADR-0005 D38).");
    end
    if ~isstruct(s) || ~isequal(size(s), [1 12]) || ~isfield(s, "omega_rad_s")
        error("propulsion:input", "s must be the 1x12 state of propulsion.rotorArrayStepInit.");
    end
    if ~isa(dt, "double") || ~isscalar(dt) || ~isreal(dt) || ~isfinite(dt) || dt <= 0
        error("propulsion:input", "dt must be a finite positive double scalar.");
    end
    rotor_speed_rad_s = NaN(12, 1);
    for i = 1:numel(p_rotor)
        ref = shaft_ref_rad_s(i);
        omega = s(i).omega_rad_s;
        if ~isa(omega, "double") || ~isscalar(omega) || ~isreal(omega) || ~isfinite(omega) || ~isfinite(ref)
            error("propulsion:input", "Shaft reference and s.omega_rad_s must be finite (the clamp below would hide a NaN).");
        end
        if ref > omega
            tau = p_propulsion.time_constant_up_s * p_rotor(i).time_constant_scale;
        else
            tau = p_propulsion.time_constant_down_s * p_rotor(i).time_constant_scale;
        end
        omega = ref + (omega - ref) * exp(-dt / tau);
        omega = min(max(omega, 0), p_propulsion.SIM_GZ_EC_MAX * p_rotor(i).omega_max_scale);
        s(i).omega_rad_s = omega;
        rotor_speed_rad_s(i) = omega;
    end
end
