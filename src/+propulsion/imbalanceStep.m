function imbalance_force_frd_n = imbalanceStep(rotor_speed_rad_s, rotor_angle_rad, p_rotor, p_propulsion)
%IMBALANCESTEP Rotating force of every unbalanced propeller on its hub (model block imbalance, issue #153).
%   imbalance_force_frd_n = propulsion.imbalanceStep(rotor_speed_rad_s, rotor_angle_rad, p_rotor, p_propulsion)
%     rotor_speed_rad_s, rotor_angle_rad  12x1 from propulsion.motorMechanicalStep
%   imbalance_force_frd_n: 3x12 FRD, propulsion.hubWrench adds column i at hub i; NaN after rotor N = numel(p_rotor).
%   p_propulsion.imbalance false: -0, which leaves every bit of the hub force. True: propulsion.imbalanceForce with
%   imbalance_mass_kg, imbalance_radius_m and imbalance_phase_rad of each rotor, at every propeller level.
%   Error ids: propulsion:input, propulsion:params.
    imbalance_force_frd_n = NaN(3, 12);
    for i = 1:numel(p_rotor)
        imbalance_force_frd_n(:, i) = -zeros(3, 1);
    end
    if ~p_propulsion.imbalance
        return
    end
    if ~isfield(p_rotor, "imbalance_mass_kg") || ~isfield(p_rotor, "imbalance_radius_m") || ~isfield(p_rotor, "imbalance_phase_rad")
        error("propulsion:params", "imbalance needs imbalance_mass_kg, imbalance_radius_m and imbalance_phase_rad in p_rotor.");
    end
    checkRotorSlots(rotor_speed_rad_s, numel(p_rotor));
    checkRotorSlots(rotor_angle_rad, numel(p_rotor));
    for i = 1:numel(p_rotor)
        pr = p_rotor(i);
        if ~(finiteScalar(pr.imbalance_mass_kg) && pr.imbalance_mass_kg >= 0 && finiteScalar(pr.imbalance_radius_m) ...
                && pr.imbalance_radius_m >= 0 && finiteScalar(pr.imbalance_phase_rad)) ...
                || ~(abs(sum(pr.axis_frd .^ 2) - 1) <= 1e-9)
            error("propulsion:params", "p_rotor(%d): imbalance mass and radius >= 0, finite phase, axis_frd a unit vector.", i);
        end
        imbalance_force_frd_n(:, i) = propulsion.imbalanceForce(rotor_angle_rad(i), rotor_speed_rad_s(i), pr.axis_frd, ...
            pr.imbalance_mass_kg, pr.imbalance_radius_m, pr.imbalance_phase_rad);
    end
end

function ok = finiteScalar(x)
    ok = isa(x, "double") && isscalar(x) && isreal(x) && isfinite(x);
end
