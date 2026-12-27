function omega_rad_s = dcMotorSpeedStep(omega_rad_s, duty, coasting, bus_voltage_v, load_torque_coeff_nm_s2, motor, dt)
%DCMOTORSPEEDSTEP Shaft speed of one rotor after dt, level dcMotor (issue #86, docs/PLANT_ARCHITECTURE.md 7.3 L1).
%   omega_rad_s = propulsion.dcMotorSpeedStep(omega_rad_s, duty, coasting, bus_voltage_v, load_torque_coeff_nm_s2, motor, dt)
%     omega_rad_s              rotor speed at the start of the step, >= 0
%     duty, coasting           from propulsion.escGovernorStep, held over the step, as bus_voltage_v
%     load_torque_coeff_nm_s2  propeller drag torque / omega^2, held over the step: torque_scale k_Q for gzHover and gzFull
%     motor                    from propulsion.escMotorCalibration;  dt  s, > 0
%   One RK4 step of J_r domega/dt = K_t i_m(omega) - K_t i_0 - load_torque_coeff_nm_s2 omega^2 with i_m from propulsion.dcMotorCurrent.
%   omega stays >= 0; a rotor at rest starts only when K_t i_m exceeds the friction torque K_t i_0.
%   Code generation compatible. The caller checks the inputs, as for propulsion.rotorStep.
    a1 = acceleration(omega_rad_s, duty, coasting, bus_voltage_v, load_torque_coeff_nm_s2, motor);
    a2 = acceleration(omega_rad_s + dt / 2 * a1, duty, coasting, bus_voltage_v, load_torque_coeff_nm_s2, motor);
    a3 = acceleration(omega_rad_s + dt / 2 * a2, duty, coasting, bus_voltage_v, load_torque_coeff_nm_s2, motor);
    a4 = acceleration(omega_rad_s + dt * a3, duty, coasting, bus_voltage_v, load_torque_coeff_nm_s2, motor);
    omega_rad_s = max(0, omega_rad_s + dt / 6 * (a1 + 2 * a2 + 2 * a3 + a4));   % friction and drag do not turn it backwards
end

function a = acceleration(omega, duty, coasting, bus_voltage_v, load_torque_coeff_nm_s2, motor)
    omega = max(0, omega);
    current = propulsion.dcMotorCurrent(duty, coasting, bus_voltage_v, omega, motor);
    a = (motor.torque_constant_nm_a * (current - motor.no_load_current_a) - load_torque_coeff_nm_s2 * omega^2) ...
        / motor.rotor_inertia_kg_m2;
end
