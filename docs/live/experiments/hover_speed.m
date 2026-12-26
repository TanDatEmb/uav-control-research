function speed = hover_speed(p)
%HOVER_SPEED Rotor speed (rad/s) at which the thrust k_F omega^2 of all rotors carries the weight.
    speed = sqrt(p.mass_properties.mass_kg * p.vehicle.gravity_m_s2 / (p.n_rotor * p.propulsion.motor_thrust_coeff_n_s2));
end
