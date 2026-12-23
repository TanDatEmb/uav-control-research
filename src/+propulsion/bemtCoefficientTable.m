function coefficients = bemtCoefficientTable(blade, advance_ratio)
%BEMTCOEFFICIENTTABLE Table for the propeller level advanceRatioTable, computed from the blade data of bemt (issue #155).
%   coefficients = propulsion.bemtCoefficientTable(blade, advance_ratio)
%     blade          from propulsion.bemtCalibration
%     advance_ratio  Nx1, strictly increasing, J = V_c / (n D) in axial flow, inside the validity of bemt
%   coefficients: advance_ratio, thrust_coeff C_T and power_coeff C_P (Nx1, propeller convention, propulsion.propellerThrustTorque)
%   and diameter_m = 2 R. A stand-in until measured tables exist (#137): in axial flow it repeats bemt, without the effect of
%   the in-plane speed on thrust and torque. Compute it once, with the parameters. Error id: propulsion:params.
    n = 100;   % rev/s; the coefficients do not depend on it
    diameter = 2 * blade.radius_m;
    rho = blade.reference_density_kg_m3;
    thrustCoeff = zeros(numel(advance_ratio), 1);
    powerCoeff = thrustCoeff;
    for k = 1:numel(advance_ratio)
        [thrust, torque, valid] = propulsion.bemtThrustTorque(2 * pi * n, advance_ratio(k) * n * diameter, 0, rho, blade);
        if ~valid
            error("propulsion:params", "bemt is not valid at advance ratio %g.", advance_ratio(k));
        end
        thrustCoeff(k) = thrust / (rho * n^2 * diameter^4);
        powerCoeff(k) = 2 * pi * torque / (rho * n^2 * diameter^5);
    end
    coefficients = struct("advance_ratio", advance_ratio(:), "thrust_coeff", thrustCoeff, "power_coeff", powerCoeff, ...
        "diameter_m", diameter);
end
