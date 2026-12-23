function [duty, coasting, esc_integrator] = escGovernorStep(command_rad_s, omega_rad_s, esc_integrator, bus_voltage_v, omega_max_rad_s, rotor_moment_coeff_nm_s2, motor, dt)
%ESCGOVERNORSTEP Closed-loop speed ESC of one rotor, level governor (issue #86, docs/PLANT_ARCHITECTURE.md 7.4 L1).
%   [duty, coasting, esc_integrator] = propulsion.escGovernorStep(command_rad_s, omega_rad_s, esc_integrator, ...
%       bus_voltage_v, omega_max_rad_s, rotor_moment_coeff_nm_s2, motor, dt)
%     command_rad_s    speed command (actuator_outputs.output), limited here to [0, omega_max_rad_s]
%     omega_rad_s      rotor speed at the start of the step, >= 0
%     esc_integrator   K_i int(e) dt, in duty (state, propulsion.rotorStepInit)
%     bus_voltage_v    V_bus > 0;  omega_max_rad_s  SIM_GZ_EC_MAX * omega_max_scale;  rotor_moment_coeff_nm_s2  k_Q
%     motor            from propulsion.escMotorCalibration;  dt  s, > 0
%   Feedforward i_ff = k_Q ref^2 / K_t + i_0, d_ff = (K_e ref + R_m i_ff) / V_bus; e = ref - omega;
%   d = d_ff + K_p e + esc_integrator, limited to i_m <= esc_current_max_a, with esc_braking to
%   i_m >= -esc_brake_current_max_a (without braking the motor current stops at 0, propulsion.dcMotorCurrent), and last
%   to [0, 1]: a rotor so fast that K_e omega > V_bus + R_m esc_brake_current_max_a brakes harder than the limit at d = 1.
%   The integrator holds its value while a limit is active. A voltage or load that differs from the feedforward is
%   taken up by the integrator.
%   Command 0 (disarmed): the ESC coasts, duty 0 and no motor current (coasting true), integrator 0.
%   Code generation compatible. The caller checks the inputs, as for propulsion.rotorStep. Not wired in yet.
    ref = min(max(command_rad_s, 0), omega_max_rad_s);
    coasting = ref == 0;
    if coasting
        duty = 0;
        esc_integrator = 0;
    else
        kt = motor.torque_constant_nm_a;
        resistance = motor.winding_resistance_ohm;
        backEmf = kt * omega_rad_s;   % V, K_e = K_t
        currentRef = rotor_moment_coeff_nm_s2 * ref^2 / kt + motor.no_load_current_a;
        speedError = ref - omega_rad_s;
        wanted = (kt * ref + resistance * currentRef) / bus_voltage_v + motor.governor_kp * speedError + esc_integrator;
        duty = min(wanted, (backEmf + resistance * motor.esc_current_max_a) / bus_voltage_v);
        if motor.esc_braking
            duty = max(duty, (backEmf - resistance * motor.esc_brake_current_max_a) / bus_voltage_v);
        end
        duty = min(max(duty, 0), 1);
        limited = duty ~= wanted || (~motor.esc_braking && duty * bus_voltage_v <= backEmf);
        if ~limited
            esc_integrator = esc_integrator + motor.governor_ki * speedError * dt;
        end
    end
end
