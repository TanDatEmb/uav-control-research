function [rotor_speed_rad_s, rotor_angle_rad, rotor_acceleration_rad_s2, s] = motorMechanicalStep(shaft_ref_rad_s, esc_duty, ...
    rotor_torque_nm, s, power, p_rotor, p_propulsion, dt)
%MOTORMECHANICALSTEP Shaft speed of every motor (model block motor_mechanical, ADR-0006 D76).
%   [rotor_speed_rad_s, rotor_angle_rad, rotor_acceleration_rad_s2, s] = propulsion.motorMechanicalStep(shaft_ref_rad_s, esc_duty, ...
%       rotor_torque_nm, s, power, p_rotor, p_propulsion, dt)
%     shaft_ref_rad_s  12x1 from propulsion.motorElectricalStep
%     esc_duty         12x1 from propulsion.escStep (dcMotor only)
%     rotor_torque_nm  12x1, propeller torque at the start-of-step speed, propulsion.propellerStep (dcMotor only)
%     s                1x12 state of propulsion.rotorArrayStepInit (omega_rad_s and rotor_angle_rad), slots after N unchanged
%     power            PowerBus bus (dcMotor: bus_voltage_v);  dt  s, > 0
%   rotor_speed_rad_s, rotor_angle_rad, rotor_acceleration_rad_s2: 12x1, NaN after rotor N = numel(p_rotor).
%   rotor_acceleration_rad_s2: change of the speed in this step / dt, for propulsion.hubWrench at level momentum.
%   gzLag: omega = ref + (omega - ref) exp(-dt/tau), tau = tau_up if ref > omega else tau_down, times
%   time_constant_scale; then clamped to [0, SIM_GZ_EC_MAX * omega_max_scale] (the formula of propulsion.motorStep).
%   dcMotor: propulsion.dcMotorSpeedStep with the load coefficient rotor_torque_nm / omega^2 (below 50 rad/s
%   torque_scale k_Q: there one step can change the speed by several percent, and a held quotient of a torque that is not
%   quadratic, or negative, would be wrong; k_Q omega^2 is there below a tenth of the friction, but the torque of bemt in
%   wind can be larger in size, so the acceleration jumps at 50 rad/s); reference 0 means a coasting ESC; no time constant and
%   no clamp, the ESC limits the reference.
%   The angle (propulsion.rotorAngleStep, at the new speed) is integrated only with p_propulsion.imbalance; it stays
%   at its start value otherwise.
%   Error ids: propulsion:input, propulsion:params.
    dcMotor = p_propulsion.level.motor == propulsion.MotorModel.dcMotor;
    if ~dcMotor && p_propulsion.level.motor ~= propulsion.MotorModel.gzLag
        error("propulsion:params", "This motor level is not implemented (ADR-0005 D38).");
    end
    if ~isstruct(s) || ~isequal(size(s), [1 12]) || ~isfield(s, "omega_rad_s") || ~isfield(s, "rotor_angle_rad")
        error("propulsion:input", "s must be the 1x12 state of propulsion.rotorArrayStepInit.");
    end
    if ~isa(dt, "double") || ~isscalar(dt) || ~isreal(dt) || ~isfinite(dt) || dt <= 0
        error("propulsion:input", "dt must be a finite positive double scalar.");
    end
    if dcMotor
        startSpeed = NaN(12, 1);
        for i = 1:numel(p_rotor)
            startSpeed(i) = s(i).omega_rad_s;
        end
        checkMotorInputs(p_propulsion, power, startSpeed, numel(p_rotor));
        checkRotorSlots(shaft_ref_rad_s, numel(p_rotor));
        checkRotorSlots(rotor_torque_nm, numel(p_rotor));
        checkDuty(esc_duty, numel(p_rotor));
    end
    rotor_speed_rad_s = NaN(12, 1);
    rotor_angle_rad = NaN(12, 1);
    rotor_acceleration_rad_s2 = NaN(12, 1);
    for i = 1:numel(p_rotor)
        ref = shaft_ref_rad_s(i);
        omega = s(i).omega_rad_s;
        if ~isa(omega, "double") || ~isscalar(omega) || ~isreal(omega) || ~isfinite(omega) || ~isfinite(ref)
            error("propulsion:input", "Shaft reference and s.omega_rad_s must be finite (the clamp below would hide a NaN).");
        end
        if dcMotor
            loadCoeff = p_rotor(i).torque_scale * p_propulsion.rotor_moment_coeff_nm_s2;
            if omega >= 50
                loadCoeff = rotor_torque_nm(i) / omega^2;
            end
            omega = propulsion.dcMotorSpeedStep(omega, esc_duty(i), ref == 0, power.bus_voltage_v, loadCoeff, ...
                p_propulsion.motor, dt);
        else
            if ref > omega
                tau = p_propulsion.time_constant_up_s * p_rotor(i).time_constant_scale;
            else
                tau = p_propulsion.time_constant_down_s * p_rotor(i).time_constant_scale;
            end
            omega = ref + (omega - ref) * exp(-dt / tau);
            omega = min(max(omega, 0), p_propulsion.SIM_GZ_EC_MAX * p_rotor(i).omega_max_scale);
        end
        rotor_acceleration_rad_s2(i) = (omega - s(i).omega_rad_s) / dt;
        s(i).omega_rad_s = omega;
        if p_propulsion.imbalance
            if ~isfinite(s(i).rotor_angle_rad)
                error("propulsion:input", "s.rotor_angle_rad must be finite.");
            end
            s(i).rotor_angle_rad = propulsion.rotorAngleStep(s(i).rotor_angle_rad, omega, p_rotor(i).spin_dir, dt);
        end
        rotor_angle_rad(i) = s(i).rotor_angle_rad;
        rotor_speed_rad_s(i) = omega;
    end
end
