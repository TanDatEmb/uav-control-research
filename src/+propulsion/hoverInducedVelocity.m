function induced_velocity_m_s = hoverInducedVelocity(thrust_n, air_density_kg_m3, radius_m)
%HOVERINDUCEDVELOCITY Induced velocity of a hovering rotor from momentum theory (issue #154).
%   induced_velocity_m_s = propulsion.hoverInducedVelocity(thrust_n, air_density_kg_m3, radius_m)
%     v_h = sqrt(T / (2 rho pi R^2)); 0 for a thrust <= 0.
%   For the vortex-ring bounds pass the thrust the rotor would have in hover at its present speed, not the thrust of the
%   moment (climb, descent and ground effect change that one): k_F omega^2 rho / rho0 with the air density rho, where
%   rho0 is the density k_F belongs to (1.225 kg/m^3). Then v_h = lambda_h omega R (docs/PLANT_ARCHITECTURE.md 7.1) at
%   any density.
%   Code generation compatible. The caller checks the inputs (density and radius > 0). Not wired in yet.
    induced_velocity_m_s = sqrt(max(thrust_n, 0) / (2 * air_density_kg_m3 * pi * radius_m^2));
end
