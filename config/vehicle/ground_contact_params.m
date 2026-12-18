function entries = ground_contact_params()
%GROUND_CONTACT_PARAMS Placeholder landing-gear contact parameters (one dictionary entry).
%   Four spring-damper feet below the body, flat ground at ground_z_ned_m (NED, ADR-0001), SI units.
%   Stiffness 2e4 N/m per foot gives a heave frequency of 231 rad/s (omega*h = 0.06 at 0.25 ms, below
%   the RK4 design limit 0.5). Damping 175 N s/m per foot gives a heave damping ratio of 1.01 and 1.5
%   in roll and pitch, so the linear model does not oscillate about rest (a hard drop still hops once, because
%   the ground never pulls). Damping ramps in over the first
%   damping_ramp_depth_m of penetration so the contact force is continuous at touch-down.
%   Sliding friction (Coulomb, coefficient 0.5 as rubber or plastic feet on a hard floor) is regularised:
%   the force is mu*Fn*vt/sqrt(vt^2 + vs^2) with vs = 8 mm/s: smooth, linear at low speed and mu*Fn well
%   above it, with no stiction. At rest it acts as a damper mu*W/vs = 0.92 kN s/m on the whole vehicle; the fastest eigenvalue of the
%   linearised vehicle at rest (roll/pitch coupled with translation) gives rate*h = 0.47 at 0.25 ms (limit 0.5). Price: a push F below mu*W makes the vehicle creep at vs*F/sqrt((mu*W)^2 - F^2).
    entries.ground_contact_params = struct( ...
        "contact_pos_frd_m", [0.15 0.15 -0.15 -0.15; 0.15 -0.15 0.15 -0.15; 0.10 0.10 0.10 0.10], ... % m, 3xN feet in FRD
        "stiffness_n_m", 2e4, ...          % N/m per foot
        "damping_n_s_m", 175, ...          % N s/m per foot
        "damping_ramp_depth_m", 1e-4, ...  % m, penetration over which damping ramps in
        "ground_z_ned_m", 0, ...           % m, ground height in NED (down positive)
        "friction_coefficient", 0.5, ...   % -, Coulomb sliding friction at the feet
        "friction_regularization_speed_m_s", 8e-3);   % m/s, regularisation speed (friction is 71 % of mu*Fn at this speed)
end
