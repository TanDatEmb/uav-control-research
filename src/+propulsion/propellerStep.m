function [thrust_n, torque_nm, drag_frd_n, rolling_frd_nm, valid] = propellerStep(rotor_speed_rad_s, env, p_rotor, ...
    p_propulsion)
%PROPELLERSTEP Aerodynamics of every propeller (model block propeller_aero, ADR-0006 D76).
%   [thrust_n, torque_nm, drag_frd_n, rolling_frd_nm, valid] = propulsion.propellerStep(rotor_speed_rad_s, env, ...
%       p_rotor, p_propulsion)
%     rotor_speed_rad_s  12x1 from propulsion.motorMechanicalStep
%     env                RotorEnvironment bus; gzFull reads the air velocity and the body rates, gzHover nothing
%   thrust_n and torque_nm (12x1, magnitudes along and about the thrust axis) are NaN after rotor N = numel(p_rotor);
%   drag_frd_n and rolling_frd_nm (3x12, FRD, zero after N) are SUBTRACTED by propulsion.hubWrench; valid 12x1 logical.
%     gzHover  T = thrust_scale k_F omega^2, Q = torque_scale k_Q omega^2, no drag, no rolling moment
%     gzFull   T and Q as gzHover, drag = lambda_1 omega v_perp, rolling = mu_1 omega v_perp (gz: no spin sign);
%              v_perp = v - (v . a) a, v = air_velocity + body_rates x r_i; the scales do not act on them
%   Error id: propulsion:params.
    full = p_propulsion.level.propeller == propulsion.PropellerModel.gzFull;
    if ~full && p_propulsion.level.propeller ~= propulsion.PropellerModel.gzHover
        error("propulsion:params", "Only propeller levels gzHover and gzFull exist (ADR-0005 D38).");
    end
    if p_propulsion.ground_effect || p_propulsion.vortex_ring || p_propulsion.imbalance
        error("propulsion:params", "ground_effect, vortex_ring and imbalance are not implemented yet; all must be false.");
    end
    thrust_n = NaN(12, 1);
    torque_nm = NaN(12, 1);
    drag_frd_n = zeros(3, 12);
    rolling_frd_nm = zeros(3, 12);
    valid = false(12, 1);
    for i = 1:numel(p_rotor)
        omega = rotor_speed_rad_s(i);
        thrust_n(i) = p_rotor(i).thrust_scale * (p_propulsion.motor_thrust_coeff_n_s2 * omega^2);
        torque_nm(i) = p_rotor(i).torque_scale * (p_propulsion.rotor_moment_coeff_nm_s2 * omega^2);
        if full
            axis_frd = p_rotor(i).axis_frd;
            hubVelocity = env.air_velocity_frd_m_s + cross(env.body_rates_frd_rad_s, p_rotor(i).position_frd_m);
            inPlaneVelocity = hubVelocity - (hubVelocity' * axis_frd) * axis_frd;
            drag_frd_n(:, i) = p_propulsion.rotor_drag_coeff_n_s2_m * omega * inPlaneVelocity;
            rolling_frd_nm(:, i) = p_propulsion.rolling_moment_coeff_nm_s2_m * omega * inPlaneVelocity;
        end
        valid(i) = true;
    end
end
