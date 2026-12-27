function [y, s] = rotorStep(omega_ref_rad_s, s, env, power, pr, p_propulsion, dt)
%ROTORSTEP One step of one rotor (ESC, motor and shaft, propeller, effect on the body), ADR-0005 D33, D34.
%   [y, s] = propulsion.rotorStep(omega_ref_rad_s, s, env, power, pr, p_propulsion, dt)
%     omega_ref_rad_s  rad/s, speed command of this rotor (one actuator_outputs.output slot; 0 disarmed)
%     s                state from propulsion.rotorStepInit, returned updated
%     env              RotorEnvironment bus (plant.rotorEnvironment); propeller gzFull reads the air velocity
%                      and the body rates, bemt and advanceRatioTable also the density, L0 reads nothing
%     power            PowerBus bus; read by ESC governor and motor dcMotor
%     pr               one element of p_rotor (config/vehicle/rotor_params.m): position_frd_m, spin_dir (+1 CCW seen
%                      from above), axis_frd (unit thrust axis, FRD), thrust_scale, torque_scale, time_constant_scale,
%                      omega_max_scale
%     p_propulsion     non-tunable: level (propeller, motor, esc, rotor_body enums), the logical switches of ADR-0005
%                      D38 (false at L0), time_constant_up_s, time_constant_down_s, SIM_GZ_EC_MAX (rad/s),
%                      motor_thrust_coeff_n_s2 (k_F, N s^2/rad^2), rotor_moment_coeff_nm_s2 (k_Q, N m s^2/rad^2),
%                      rotor_drag_coeff_n_s2_m (k_H, N s^2/(rad m)), rolling_moment_coeff_nm_s2_m (k_roll, N m s^2/(rad m)),
%                      blade (propulsion.bemtCalibration), advance_ratio_table (config/vehicle/rotor_params.m),
%                      motor (propulsion.escMotorCalibration)
%     dt               s, > 0
%   y: force_frd_n and moment_frd_nm (3x1, column i of RotorWrench, acting at hub i), rotor_speed_rad_s,
%   rotor_thrust_n, motor_current_a, battery_current_a, esc_duty, winding_temperature_degc, propeller_model_valid.
%   Levels (docs/PLANT_ARCHITECTURE.md section 7):
%     ESC passThrough      speed reference = command, not clamped
%     Motor gzLag          omega = ref + (omega - ref) exp(-dt/tau), tau = tau_up if ref > omega else tau_down,
%                          tau scaled by time_constant_scale; then clamped to [0, SIM_GZ_EC_MAX * omega_max_scale]
%                          (the formula of propulsion.motorStep)
%     ESC governor         duty from propulsion.escGovernorStep at the start-of-step speed, limited reference, 0 = coasting
%     Motor dcMotor        currents (at the start-of-step speed) and speed from propulsion.dcMotorCurrent and
%                          propulsion.dcMotorSpeedStep, load Q / omega^2 at the start-of-step speed (below 50 rad/s
%                          torque_scale k_Q); only together with governor; time_constant_scale has no effect
%     Propeller gzHover    T = thrust_scale k_F omega^2, Q = torque_scale k_Q omega^2, H = 0, M_roll = 0
%     Propeller gzFull     T and Q as gzHover, H = -k_H omega v_perp, M_roll = -k_roll omega v_perp (gz: no spin sign);
%                          v_perp = v - (v . axis_frd) axis_frd, v = air_velocity + body_rates x r_i; the scales do not act on H, M_roll
%     Propeller bemt       T and torque from propulsion.bemtThrustTorque, less propulsion.rotorDragTorque, times the
%                          scales, H as gzFull, M_roll with the spin sign
%     Propeller advanceRatioTable  as bemt, but T and Q from C_T(J), C_P(J)
%     Switch ground_effect  T times propulsion.groundEffectFactor at the hub, any propeller level
%     Switch vortex_ring   propeller_model_valid also false in the vortex-ring range (propulsion.inVortexRing)
%     Switch imbalance     F also propulsion.imbalanceForce at the rotor angle, which is integrated only then
%     Body reactionOnly    F = T a + H, M = -s_i Q a + M_roll (a = axis_frd; L0 a = [0; 0; -1] gives M = [0; 0; s_i Q])
%     Body momentum        M also -s_i J_r (domega/dt a + omega (body_rates x a)), domega/dt the mean over the step
%   Scalar reference of the stages the loop and the model run (propulsion.rotorArrayStep): tests/propulsionStagesTest.m
%   compares them bit for bit, so a new level goes into both. Inputs are not checked here. Any other level
%   or the switch winding_inductance or winding_temperature raises propulsion:params (not implemented yet).
    if (p_propulsion.level.esc ~= propulsion.EscModel.passThrough && p_propulsion.level.esc ~= propulsion.EscModel.governor) ...
            || (p_propulsion.level.motor ~= propulsion.MotorModel.gzLag ...
            && p_propulsion.level.motor ~= propulsion.MotorModel.dcMotor) ...
            || (p_propulsion.level.propeller ~= propulsion.PropellerModel.gzHover ...
            && p_propulsion.level.propeller ~= propulsion.PropellerModel.gzFull ...
            && p_propulsion.level.propeller ~= propulsion.PropellerModel.bemt ...
            && p_propulsion.level.propeller ~= propulsion.PropellerModel.advanceRatioTable) ...
            || (p_propulsion.level.rotor_body ~= propulsion.RotorBodyModel.reactionOnly ...
            && p_propulsion.level.rotor_body ~= propulsion.RotorBodyModel.momentum)
        error("propulsion:params", "This level is not implemented (ADR-0005 D38).");
    end
    if p_propulsion.winding_inductance || p_propulsion.winding_temperature
        error("propulsion:params", "winding_inductance and winding_temperature are not implemented yet and must be false.");
    end

    checkMotorEscPair(p_propulsion.level);

    omega = s.omega_rad_s;
    startSpeed = omega;
    duty = 0;
    motorCurrent = 0;
    batteryCurrent = 0;
    if p_propulsion.level.motor == propulsion.MotorModel.dcMotor
        % ESC governor and motor dcMotor
        voltage = power.bus_voltage_v;
        motor = p_propulsion.motor;
        loadCoeff = pr.torque_scale * p_propulsion.rotor_moment_coeff_nm_s2;
        if omega >= 50
            [~, startTorque] = thrustTorque(omega, env, pr, p_propulsion);
            loadCoeff = startTorque / omega^2;
        end
        [duty, coasting, s.esc_integrator] = propulsion.escGovernorStep(omega_ref_rad_s, omega, s.esc_integrator, voltage, ...
            p_propulsion.SIM_GZ_EC_MAX * pr.omega_max_scale, p_propulsion.rotor_moment_coeff_nm_s2, motor, dt);
        [motorCurrent, batteryCurrent] = propulsion.dcMotorCurrent(duty, coasting, voltage, omega, motor);
        omega = propulsion.dcMotorSpeedStep(omega, duty, coasting, voltage, loadCoeff, motor, dt);
    else
        % ESC passThrough
        ref = omega_ref_rad_s;

        % Motor gzLag
        if ref > omega
            tau = p_propulsion.time_constant_up_s * pr.time_constant_scale;
        else
            tau = p_propulsion.time_constant_down_s * pr.time_constant_scale;
        end
        omega = ref + (omega - ref) * exp(-dt / tau);
        omega = min(max(omega, 0), p_propulsion.SIM_GZ_EC_MAX * pr.omega_max_scale);
    end
    s.omega_rad_s = omega;

    [thrust, torque, valid] = thrustTorque(omega, env, pr, p_propulsion);

    % Ground effect on the thrust, vortex-ring flag; both work at every propeller level
    if p_propulsion.ground_effect
        thrust = propulsion.groundEffectFactor(env.height_agl_m, env.down_axis_frd, pr.position_frd_m, ...
            p_propulsion.blade.radius_m) * thrust;
    end
    if p_propulsion.vortex_ring && omega >= 1
        v = env.air_velocity_frd_m_s + cross(env.body_rates_frd_rad_s, pr.position_frd_m);
        hover = p_propulsion.motor_thrust_coeff_n_s2 * omega^2 ...
            * (env.air_density_kg_m3 / p_propulsion.blade.reference_density_kg_m3);
        valid = valid && ~propulsion.inVortexRing(v' * pr.axis_frd, ...
            propulsion.hoverInducedVelocity(hover, env.air_density_kg_m3, p_propulsion.blade.radius_m));
    end

    % Rotor on body: reaction torque, at every level
    force = thrust * pr.axis_frd;
    moment = -pr.spin_dir * torque * pr.axis_frd;

    % Every propeller level above gzHover: rotor drag and rolling moment against the in-plane air velocity at the hub
    if p_propulsion.level.propeller ~= propulsion.PropellerModel.gzHover
        hubVelocity = env.air_velocity_frd_m_s + cross(env.body_rates_frd_rad_s, pr.position_frd_m);
        inPlaneVelocity = hubVelocity - (hubVelocity' * pr.axis_frd) * pr.axis_frd;
        force = force - p_propulsion.rotor_drag_coeff_n_s2_m * omega * inPlaneVelocity;
        rolling = p_propulsion.rolling_moment_coeff_nm_s2_m * omega * inPlaneVelocity;
        if p_propulsion.level.propeller ~= propulsion.PropellerModel.gzFull
            rolling = pr.spin_dir * rolling;
        end
        moment = moment - rolling;
    end

    % Rotor on body momentum: minus the rate of change of the rotor momentum spin_dir J_r omega axis
    if p_propulsion.level.rotor_body == propulsion.RotorBodyModel.momentum
        moment = moment - pr.spin_dir * p_propulsion.motor.rotor_inertia_kg_m2 ...
            * ((omega - startSpeed) / dt * pr.axis_frd + omega * cross(env.body_rates_frd_rad_s, pr.axis_frd));
    end

    % Propeller imbalance: a force that turns with the rotor
    if p_propulsion.imbalance
        s.rotor_angle_rad = propulsion.rotorAngleStep(s.rotor_angle_rad, omega, pr.spin_dir, dt);
        force = force + propulsion.imbalanceForce(s.rotor_angle_rad, omega, pr.axis_frd, pr.imbalance_mass_kg, ...
            pr.imbalance_radius_m, pr.imbalance_phase_rad);
    end

    y.force_frd_n = force;
    y.moment_frd_nm = moment;
    y.rotor_speed_rad_s = omega;
    y.rotor_thrust_n = thrust;
    y.motor_current_a = motorCurrent;
    y.battery_current_a = batteryCurrent;
    y.esc_duty = duty;
    y.winding_temperature_degc = s.winding_temperature_degc;
    y.propeller_model_valid = valid;
end

function [thrust, torque, valid] = thrustTorque(omega, env, pr, p_propulsion)
    % Propeller gzHover, and the thrust and torque of gzFull
    thrust = pr.thrust_scale * (p_propulsion.motor_thrust_coeff_n_s2 * omega^2);
    torque = pr.torque_scale * (p_propulsion.rotor_moment_coeff_nm_s2 * omega^2);
    valid = true;

    % Propeller bemt: thrust and torque from the hub air velocity and the density
    if p_propulsion.level.propeller == propulsion.PropellerModel.bemt
        v = env.air_velocity_frd_m_s + cross(env.body_rates_frd_rad_s, pr.position_frd_m);
        climb = v' * pr.axis_frd;
        inPlaneSpeed = sqrt(sum((v - climb * pr.axis_frd) .^ 2));
        [thrust, torque, valid] = propulsion.bemtThrustTorque(omega, climb, inPlaneSpeed, ...
            env.air_density_kg_m3, p_propulsion.blade);
        torque = torque - propulsion.rotorDragTorque(omega, inPlaneSpeed, p_propulsion.rotor_drag_coeff_n_s2_m);
        thrust = pr.thrust_scale * thrust;
        torque = pr.torque_scale * torque;
    end

    % Propeller advanceRatioTable: thrust and torque from the climb speed and the density, in rev/s and the diameter
    if p_propulsion.level.propeller == propulsion.PropellerModel.advanceRatioTable
        t = p_propulsion.advance_ratio_table;
        v = env.air_velocity_frd_m_s + cross(env.body_rates_frd_rad_s, pr.position_frd_m);
        [cT, cP, valid] = propulsion.propellerCoefficients(propulsion.advanceRatio(v' * pr.axis_frd, omega, t.diameter_m), ...
            t.advance_ratio, t.thrust_coeff, t.power_coeff);
        [thrust, torque] = propulsion.propellerThrustTorque(cT, cP, env.air_density_kg_m3, omega, t.diameter_m);
        thrust = pr.thrust_scale * thrust;
        torque = pr.torque_scale * torque;
    end
end
