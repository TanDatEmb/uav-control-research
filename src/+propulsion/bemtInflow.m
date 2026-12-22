function [inflow_ratio, converged] = bemtInflow(advance_ratio_inplane, climb_ratio, blade)
%BEMTINFLOW Total inflow ratio lambda of the rotor, uniform Glauert inflow (issue #60).
%   [inflow_ratio, converged] = propulsion.bemtInflow(advance_ratio_inplane, climb_ratio, blade)
%     advance_ratio_inplane  mu = |v_perp| / (omega R), >= 0
%     climb_ratio            lambda_c = V_c / (omega R), held by the caller at or above -0.5 lambda_h
%     blade                  from propulsion.bemtCalibration
%   Solves lambda = lambda_c + C_T(lambda) / (2 sqrt(mu^2 + lambda^2)) by Newton from lambda_h, at most 10 iterations, to a
%   last step <= 1e-12 (relative above 1). Code generation compatible, bounded run time. Not wired in yet.
    maxIterations = 10;
    tolerance = 1e-12;
    slope = -blade.solidity * blade.lift_slope_per_rad / 4;   % d C_T / d lambda
    inflow_ratio = blade.hover_inflow_ratio;
    converged = false;
    for k = 1:maxIterations
        thrustCoeff = propulsion.bemtCoefficients(advance_ratio_inplane, climb_ratio, inflow_ratio, blade);
        speed = sqrt(advance_ratio_inplane^2 + inflow_ratio^2);
        residual = inflow_ratio - climb_ratio - thrustCoeff / (2 * speed);
        gradient = 1 - slope / (2 * speed) + thrustCoeff * inflow_ratio / (2 * speed^3);
        step = residual / gradient;
        inflow_ratio = inflow_ratio - step;
        if abs(step) <= tolerance * max(1, abs(inflow_ratio))
            converged = true;
            break
        end
    end
end
