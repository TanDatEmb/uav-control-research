function rotor_wrench = hubWrench(thrust_n, torque_nm, drag_frd_n, rolling_frd_nm, p_rotor, p_propulsion)
%HUBWRENCH Force and moment of every rotor on the body at its hub (model block hub_wrench, ADR-0006 D76).
%   rotor_wrench = propulsion.hubWrench(thrust_n, torque_nm, drag_frd_n, rolling_frd_nm, p_rotor, p_propulsion) takes the
%   outputs of propulsion.propellerStep and returns the RotorWrench bus (3x12 FRD; column i acts at hub i, NaN after
%   rotor N = numel(p_rotor)).
%     reactionOnly  F = T a - drag, M = -s_i Q a - rolling, a = axis_frd (a = [0; 0; -1] gives M = [0; 0; s_i Q])
%   Error id: propulsion:params.
    if p_propulsion.level.rotor_body ~= propulsion.RotorBodyModel.reactionOnly
        error("propulsion:params", "Only rotor_body level reactionOnly exists (ADR-0005 D38).");
    end
    rotor_wrench = struct("force_frd_n", NaN(3, 12), "moment_frd_nm", NaN(3, 12));
    for i = 1:numel(p_rotor)
        axis_frd = p_rotor(i).axis_frd;
        rotor_wrench.force_frd_n(:, i) = thrust_n(i) * axis_frd - drag_frd_n(:, i);
        rotor_wrench.moment_frd_nm(:, i) = -p_rotor(i).spin_dir * torque_nm(i) * axis_frd - rolling_frd_nm(:, i);
    end
end
