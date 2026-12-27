function [thrust_coeff, torque_coeff] = bemtCoefficients(advance_ratio_inplane, climb_ratio, inflow_ratio, blade)
%BEMTCOEFFICIENTS Rotor thrust and torque coefficients of blade element theory for a given inflow (issue #60).
%   [thrust_coeff, torque_coeff] = propulsion.bemtCoefficients(advance_ratio_inplane, climb_ratio, inflow_ratio, blade)
%     mu, lambda_c, lambda as in propulsion.bemtInflow; blade from propulsion.bemtCalibration
%   docs/PLANT_ARCHITECTURE.md 7.2 L2 (Leishman, ch. 2 and 3), rotor convention, pitch taken at 0.75 R:
%     C_T = (sigma a / 2) (theta_75 / 3 (1 + 1.5 mu^2) - lambda / 2)
%     C_Q + mu C_H = kappa lambda_i C_T + lambda_c C_T + (sigma C_d0 / 8)(1 + 4.65 mu^2),  lambda_i = lambda - lambda_c
%   torque_coeff is this sum, the coefficient of the total power. The motion of the vehicle supplies mu C_H of it;
%   propulsion.rotorDragTorque takes that part off to get the shaft torque (C_Q).
%   Not the propeller convention of propulsion.propellerCoefficients. Code generation compatible.
    mu2 = advance_ratio_inplane^2;
    thrust_coeff = blade.solidity * blade.lift_slope_per_rad / 2 ...
        * (blade.pitch_75_rad / 3 * (1 + 1.5 * mu2) - inflow_ratio / 2);
    torque_coeff = (blade.induced_power_factor * (inflow_ratio - climb_ratio) + climb_ratio) * thrust_coeff ...
        + blade.solidity * blade.profile_drag_coeff / 8 * (1 + 4.65 * mu2);
end
