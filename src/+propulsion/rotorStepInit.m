function s = rotorStepInit(omega0_rad_s)
%ROTORSTEPINIT Initial state of propulsion.rotorStep for one rotor: the superset state of ADR-0005 D34.
%   s = propulsion.rotorStepInit(omega0_rad_s) with omega0_rad_s a finite real double scalar >= 0 (rad/s).
%   Fields (sized for the highest planned level, so a new level fills fields and never adds any):
%     omega_rad_s               rad/s, rotor speed (omega0_rad_s)
%     motor_current_a           A, motor winding current (0; reserved for winding_inductance, dcMotor computes it)
%     esc_integrator            -, ESC speed-governor integrator, in duty (0; ESC governor)
%     rotor_angle_rad           rad, rotor angle (0; integrated only with p_propulsion.imbalance)
%     winding_temperature_degc  degC, winding temperature (25, the RotorTelemetry L0 value; held below Motor L2)
%   Error id: propulsion:input.
    if ~isa(omega0_rad_s, "double") || ~isscalar(omega0_rad_s) || ~isreal(omega0_rad_s) || ~isfinite(omega0_rad_s) ...
            || omega0_rad_s < 0
        error("propulsion:input", "omega0_rad_s must be a finite real double scalar >= 0.");
    end
    windingAmbientDegc = 25;   % degC, L0 winding temperature (ICD RotorTelemetry, ADR-0005 D34)
    s = struct("omega_rad_s", omega0_rad_s, "motor_current_a", 0, "esc_integrator", 0, "rotor_angle_rad", 0, ...
        "winding_temperature_degc", windingAmbientDegc);
end
