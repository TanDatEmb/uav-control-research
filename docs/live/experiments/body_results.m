function r = body_results(p)
%BODY_RESULTS Quantities of docs/live/math_body.m computed from its equations, p from body_data. Never calls the model.
%   Fields: weight, omega_c, zeta (10), d_rest (11), stop (13, s per m/s), tipping (14, mu h_c / b), step (omega_c dt), damper_step (2 zeta omega_c dt).
    feet = p.contact.contact_pos_frd_m;
    m = p.mass_properties.mass_kg;
    k = size(feet, 2) * p.contact.stiffness_n_m;
    r.weight = m * p.vehicle.gravity_m_s2;
    r.omega_c = sqrt(k / m);
    r.zeta = size(feet, 2) * p.contact.damping_n_s_m / (2 * sqrt(k * m));
    r.d_rest = r.weight / k;
    r.stop = 1 / (p.contact.friction_coefficient * p.vehicle.gravity_m_s2);
    r.tipping = p.contact.friction_coefficient * feet(3, 1) / max(feet(1, :));
    r.step = r.omega_c * p.dt0;
    r.damper_step = 2 * r.zeta * r.step;
end
