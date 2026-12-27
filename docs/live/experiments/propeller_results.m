function r = propeller_results(p)
%PROPELLER_RESULTS Quantities of docs/live/math_propeller.m computed from its equations, p from propeller_data. Never calls the model.
%   Fields: thrust, torque, induced velocity v_h (2), tip speed, pitch, drag, merit (8), q_h (9), damping -dT/dV_c (11), at omegah.
    b = p.propulsion.blade;
    speed = p.propeller_operating_speed_rad_s;
    area = pi * b.radius_m^2;
    r.thrust = p.propulsion.motor_thrust_coeff_n_s2 * speed^2;
    r.torque = p.propulsion.rotor_moment_coeff_nm_s2 * speed^2;
    r.v_h = sqrt(r.thrust / (2 * b.reference_density_kg_m3 * area));
    r.tip = speed * b.radius_m;
    lambda = r.v_h / r.tip;
    slope = b.solidity * b.lift_slope_per_rad;
    r.pitch = 3 * (4 * lambda^2 / slope + lambda / 2);
    r.merit = r.thrust * r.v_h / (r.torque * speed);
    r.drag = 8 * (r.torque / (b.reference_density_kg_m3 * area * r.tip^2 * b.radius_m) - 2 * b.induced_power_factor * lambda^3) / b.solidity;
    r.q_h = slope / (8 * lambda);
    r.damping = r.thrust / r.v_h * r.q_h / (2 + r.q_h);
end
