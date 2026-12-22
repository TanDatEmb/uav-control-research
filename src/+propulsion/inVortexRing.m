function in_ring = inVortexRing(axial_velocity_m_s, hover_induced_velocity_m_s)
%INVORTEXRING True when a rotor descends inside the vortex-ring range (issue #154).
%   in_ring = propulsion.inVortexRing(axial_velocity_m_s, hover_induced_velocity_m_s)
%     axial_velocity_m_s          m/s, hub air velocity along the thrust axis, > 0 = climb (V_c, PLANT_ARCHITECTURE 7.1)
%     hover_induced_velocity_m_s  m/s, >= 0, from propulsion.hoverInducedVelocity at the current rotor speed
%   True for -2 v_h < V_c < -0.5 v_h, both bounds excluded: momentum theory has no solution for a descent between 0 and
%   2 v_h (Leishman, ch. 2), and down to 0.5 v_h the climb branch is still accepted (PLANT_ARCHITECTURE 7.2, L2).
%   Below -2 v_h is the windmill brake state, not a vortex ring; propeller level bemt (#60) has its own limit there.
%   The in-plane speed is not used, so a fast forward descent is flagged too (conservative).
%   When it is wired in: propeller_model_valid = false while in_ring is true. Code generation compatible.
    in_ring = axial_velocity_m_s < -0.5 * hover_induced_velocity_m_s ...
        && axial_velocity_m_s > -2 * hover_induced_velocity_m_s;
end
