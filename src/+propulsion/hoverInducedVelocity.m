function induced_velocity_m_s = hoverInducedVelocity(thrust_n, air_density_kg_m3, radius_m)
%HOVERINDUCEDVELOCITY Induced velocity of a hovering rotor from momentum theory (issue #154).
%   induced_velocity_m_s = propulsion.hoverInducedVelocity(thrust_n, air_density_kg_m3, radius_m)
%     v_h = sqrt(T / (2 rho pi R^2)); 0 for a thrust <= 0.
%   For the vortex-ring bounds use the hover thrust of the rotor speed, k_F omega^2, with the density k_F belongs to
%   (1.225 kg/m^3); then v_h = lambda_h omega R of docs/PLANT_ARCHITECTURE.md 7.1.
%   Code generation compatible. The caller checks the inputs (density and radius > 0). Not wired in yet.
    induced_velocity_m_s = sqrt(max(thrust_n, 0) / (2 * air_density_kg_m3 * pi * radius_m^2));
end
