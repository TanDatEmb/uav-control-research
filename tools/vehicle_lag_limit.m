function limit = vehicle_lag_limit(v)
%VEHICLE_LAG_LIMIT Slowest speed-up lag that the motor at level L1 can have (issue #355).
%   limit = vehicle_lag_limit(v), v the values of tools/vehicle_description.m: the open-loop time constant of the DC motor at hover,
%   rotor inertia over (2 k_Q hover speed + K_t^2 / R). The governor of propulsion.escMotorCalibration only makes the motor faster,
%   so a longer lag than this one is not reached at L1 (its gain is 0); level L0 takes any lag. Needs src and config/ on the path.
    rotor = rotor_params("motor_params", struct("motor_thrust_coeff_n_s2", v.thrust_coeff_n_s2));   % k_Q follows k_F
    motor = rotor.p_propulsion.motor;
    hover = sqrt(v.mass_kg * 9.80665 / (4 * v.thrust_coeff_n_s2));   % rad/s, as vehicle_derived
    damping = 2 * rotor.p_propulsion.rotor_moment_coeff_nm_s2 * hover + motor.torque_constant_nm_a^2 / motor.winding_resistance_ohm;
    limit = motor.rotor_inertia_kg_m2 / damping;
end
