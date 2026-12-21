function [y, s] = rotorStep(omega_ref_rad_s, s, env, power, pr, p_propulsion, dt)
%ROTORSTEP One step of one rotor (ESC, motor and shaft, propeller, effect on the body), ADR-0005 D33, D34.
%   [y, s] = propulsion.rotorStep(omega_ref_rad_s, s, env, power, pr, p_propulsion, dt)
%     omega_ref_rad_s  rad/s, speed command of this rotor (one actuator_outputs.output slot; 0 disarmed)
%     s                state from propulsion.rotorStepInit, returned updated
%     env              RotorEnvironment bus (plant.rotorEnvironment); not read at L0
%     power            PowerBus bus; not read at L0
%     pr               one element of p_rotor (config/vehicle/rotor_params.m): position_frd_m, spin_dir (+1 CCW seen
%                      from above), axis_frd (unit thrust axis, FRD), thrust_scale, torque_scale, time_constant_scale,
%                      omega_max_scale
%     p_propulsion     non-tunable: level (propeller, motor, esc, rotor_body enums), the logical switches of ADR-0005
%                      D38 (false at L0), time_constant_up_s, time_constant_down_s, SIM_GZ_EC_MAX (rad/s),
%                      motor_thrust_coeff_n_s2 (k_F, N s^2/rad^2), rotor_moment_coeff_n_m_s2 (k_Q, N m s^2/rad^2)
%     dt               s, > 0
%   y: force_frd_n and moment_frd_nm (3x1, column i of RotorWrench, acting at hub i), rotor_speed_rad_s,
%   rotor_thrust_n, motor_current_a, battery_current_a, esc_duty, winding_temperature_degc, propeller_model_valid.
%   Levels (docs/PLANT_ARCHITECTURE.md section 7), L0 only:
%     ESC passThrough      speed reference = command, not clamped
%     Motor gzLag          omega = ref + (omega - ref) exp(-dt/tau), tau = tau_up if ref > omega else tau_down,
%                          tau scaled by time_constant_scale; then clamped to [0, SIM_GZ_EC_MAX * omega_max_scale]
%                          (the formula of propulsion.motorStep)
%     Propeller gzHover    T = thrust_scale k_F omega^2, Q = torque_scale k_Q omega^2, H = 0
%     Body reactionOnly    F = T a, M = -s_i Q a (a = axis_frd; L0 a = [0; 0; -1] gives M = [0; 0; s_i Q])
%   Inputs are checked by propulsion.rotorArrayStep, the only caller in the loop and the model. Any level other than L0
%   or any feature switch set raises propulsion:params (none is implemented yet).
    if p_propulsion.level.esc ~= propulsion.EscModel.passThrough || p_propulsion.level.motor ~= propulsion.MotorModel.gzLag ...
            || p_propulsion.level.propeller ~= propulsion.PropellerModel.gzHover ...
            || p_propulsion.level.rotor_body ~= propulsion.RotorBodyModel.reactionOnly
        error("propulsion:params", "Only the L0 levels exist (ADR-0005 D38).");
    end
    if p_propulsion.ground_effect || p_propulsion.vortex_ring || p_propulsion.imbalance ...
            || p_propulsion.winding_inductance || p_propulsion.winding_temperature
        error("propulsion:params", "The ADR-0005 D38 feature switches are not implemented yet; all must be false.");
    end

    % ESC passThrough
    ref = omega_ref_rad_s;

    % Motor gzLag
    omega = s.omega_rad_s;
    if ref > omega
        tau = p_propulsion.time_constant_up_s * pr.time_constant_scale;
    else
        tau = p_propulsion.time_constant_down_s * pr.time_constant_scale;
    end
    omega = ref + (omega - ref) * exp(-dt / tau);
    omega = min(max(omega, 0), p_propulsion.SIM_GZ_EC_MAX * pr.omega_max_scale);
    s.omega_rad_s = omega;

    % Propeller gzHover
    thrust = pr.thrust_scale * (p_propulsion.motor_thrust_coeff_n_s2 * omega^2);
    torque = pr.torque_scale * (p_propulsion.rotor_moment_coeff_n_m_s2 * omega^2);

    % Rotor on body reactionOnly
    y.force_frd_n = thrust * pr.axis_frd;
    y.moment_frd_nm = -pr.spin_dir * torque * pr.axis_frd;
    y.rotor_speed_rad_s = omega;
    y.rotor_thrust_n = thrust;
    y.motor_current_a = 0;
    y.battery_current_a = 0;
    y.esc_duty = 0;
    y.winding_temperature_degc = s.winding_temperature_degc;
    y.propeller_model_valid = true;
end
