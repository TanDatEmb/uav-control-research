function r = allocation_results(p)
%ALLOCATION_RESULTS Quantities of docs/live/math_allocation.m from its equations, p from allocation_data. Never calls the model.
%   Fields: lx, ly, ctauf (c_tauf, m), low, high (T_min, T_max, N), a_x, a_y (4), roll, pitch, yaw (9, N m), exact (13), hover (14),
%   margin (epsilon of (8)), lift (largest lift over the weight).
    a = p.alloc;
    r.lx = abs(a.CA_ROTOR0_PX);
    r.ly = abs(a.CA_ROTOR0_PY);
    r.ctauf = abs(a.CA_ROTOR0_KM);
    r.low = p.propulsion.motor_thrust_coeff_n_s2 * a.SIM_GZ_EC_MIN^2;
    r.high = p.propulsion.motor_thrust_coeff_n_s2 * a.SIM_GZ_EC_MAX^2;
    r.a_x = min(r.lx, r.ly) / (sqrt(2) * r.ly);
    r.a_y = min(r.lx, r.ly) / (sqrt(2) * r.lx);
    r.roll = 2 * r.ly * (r.high - r.low);
    r.pitch = 2 * r.lx * (r.high - r.low);
    r.yaw = 2 * r.ctauf * (r.high - r.low);
    r.exact = (a.SIM_GZ_EC_MAX - a.SIM_GZ_EC_MIN) / (a.SIM_GZ_EC_MAX + a.SIM_GZ_EC_MIN);
    weight = p.mass_properties.mass_kg * p.vehicle.gravity_m_s2;
    r.hover = (weight / 4 - r.low) / (r.high - r.low);
    r.margin = 0.15;   % yawMargin in alloc.allocate
    r.lift = 4 * r.high / weight;
end
