function in_ring = inVortexRing(axial_velocity_m_s, hover_induced_velocity_m_s)
%INVORTEXRING True when a rotor descends inside the vortex-ring range (issue #154).
%   in_ring = propulsion.inVortexRing(axial_velocity_m_s, hover_induced_velocity_m_s)
%     axial_velocity_m_s          m/s, hub air velocity along the thrust axis, > 0 = climb (V_c, PLANT_ARCHITECTURE 7.1)
%     hover_induced_velocity_m_s  m/s, >= 0, from propulsion.hoverInducedVelocity at the current rotor speed
%   True for -2 v_h < V_c < -0.5 v_h, both bounds excluded: momentum theory has no solution for a descent between 0 and
%   2 v_h (Leishman, ch. 2), and down to 0.5 v_h the climb branch is still accepted (PLANT_ARCHITECTURE 7.2, L2).
%   This is the vortex-ring part of propeller_model_valid only: in_ring = true makes it false, in_ring = false does not
%   make it true. Below -2 v_h is the windmill brake state, not a vortex ring, but no propeller level models it, so its
%   level clears the flag there itself (7.2, L2: false for every V_c < -0.5 v_h). The flag stays true below 1 rad/s (7.2).
%   The in-plane speed is not used, so a fast forward descent is flagged too (conservative; 7.2 means low mu).
%   Code generation compatible. The caller checks the inputs. Not wired in yet.
    in_ring = axial_velocity_m_s < -0.5 * hover_induced_velocity_m_s ...
        && axial_velocity_m_s > -2 * hover_induced_velocity_m_s;
end
