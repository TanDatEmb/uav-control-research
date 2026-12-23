function force_frd_n = imbalanceForce(rotor_angle_rad, omega_rad_s, axis_frd, imbalance_mass_kg, imbalance_radius_m, phase_rad)
%IMBALANCEFORCE Rotating force of an unbalanced propeller on the hub (issue #153, ADR-0005 D38).
%   force_frd_n = propulsion.imbalanceForce(rotor_angle_rad, omega_rad_s, axis_frd, imbalance_mass_kg, ...
%                                           imbalance_radius_m, phase_rad)
%     rotor_angle_rad     rad, from propulsion.rotorAngleStep
%     omega_rad_s         rad/s, rotor speed
%     axis_frd            3x1 unit thrust axis in FRD (p_rotor(i).axis_frd)
%     imbalance_mass_kg   kg, m_u, and imbalance_radius_m, m, r_u: only the product acts. For a balance grade G
%                         (ISO 21940-11) use the propeller mass and r_u = G / omega_ref
%     phase_rad           rad, angle of the mass on the propeller, so the rotors need not shake in step
%   F = m_u r_u omega^2 (cos(b) e1 + sin(b) e2), b = rotor_angle_rad + phase_rad. e1 is body x projected on the rotor plane
%   (body y when the axis is close to body x) and e2 = axis x e1: upright, b = 0 is forward and b grows CCW from above.
%   The force acts at the hub: add it to column i of RotorWrench and plant.wrenchSum adds the moment about the origin.
%   A zero m_u r_u gives -0, which leaves every bit of the force it is added to. The switch p_propulsion.imbalance = false skips the call.
%   Code generation compatible. The caller checks the inputs, as for propulsion.rotorStep.
    if imbalance_mass_kg * imbalance_radius_m == 0
        force_frd_n = -zeros(3, 1);
        return
    end
    if abs(axis_frd(1)) < 0.9
        reference = [1; 0; 0];
    else
        reference = [0; 1; 0];
    end
    e1 = reference - sum(reference .* axis_frd) * axis_frd;
    e1 = e1 / sqrt(sum(e1 .^ 2));
    e2 = cross(axis_frd, e1);
    angle = rotor_angle_rad + phase_rad;
    force_frd_n = (imbalance_mass_kg * imbalance_radius_m * omega_rad_s^2) * (cos(angle) * e1 + sin(angle) * e2);
end
