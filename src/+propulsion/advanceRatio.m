function advance_ratio = advanceRatio(axial_velocity_m_s, omega_rad_s, diameter_m)
%ADVANCERATIO Propeller advance ratio J = V_c / (n D), n = omega / (2 pi) in rev/s (issue #155).
%   advance_ratio = propulsion.advanceRatio(axial_velocity_m_s, omega_rad_s, diameter_m)
%     axial_velocity_m_s  m/s, hub air velocity along the thrust axis, > 0 = climb (V_c, docs/PLANT_ARCHITECTURE.md 7.1)
%     omega_rad_s         rad/s, >= 0, rotor speed
%     diameter_m          m, > 0
%   Below 1 rad/s J is not defined in practice and is set to 0 (static coefficients), as for the planned level bemt.
%   Code generation compatible. The caller checks the inputs, as for propulsion.rotorStep. Not wired in yet.
    if omega_rad_s < 1
        advance_ratio = 0;
    else
        advance_ratio = axial_velocity_m_s / (omega_rad_s / (2 * pi) * diameter_m);
    end
end
