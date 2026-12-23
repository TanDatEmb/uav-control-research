function [rotor_wrench, rotor_telemetry, s] = rotorArrayStep(omega_ref_rad_s, s, env, power, p_rotor, p_propulsion, dt)
%ROTORARRAYSTEP One step of the rotor group: the stages of ADR-0006 D76 for rotors 1..N, in 12-slot buses.
%   [rotor_wrench, rotor_telemetry, s] = propulsion.rotorArrayStep(omega_ref_rad_s, s, env, power, p_rotor, p_propulsion, dt)
%     omega_ref_rad_s  16x1 double, actuator_outputs.output in rad/s; the first N = numel(p_rotor) are used
%     s                1x12 state from propulsion.rotorArrayStepInit; slots after N are carried unchanged
%     env, power       RotorEnvironment and PowerBus buses (env is read by every propeller level above gzHover and by
%                      rotor_body momentum, power by ESC governor and motor dcMotor)
%     p_rotor          1xN struct array (config/vehicle/rotor_params.m), N = CA_ROTOR_COUNT <= 12
%     p_propulsion     non-tunable levels, switches and shared constants (see propulsion.rotorStep, the scalar reference)
%     dt               s, > 0 (0.25 ms in the plant rate group)
%   rotor_wrench: RotorWrench bus (force_frd_n, moment_frd_nm, 3x12; column i acts at hub i, plant.wrenchSum sums it).
%   rotor_telemetry: RotorTelemetry bus (12x1 fields). Slots after N are NaN in numeric fields and false in
%   propeller_model_valid (ADR-0005 D35). Stages: escStep, motorElectricalStep, motorMechanicalStep, propellerStep,
%   groundEffectStep, vortexRingStep, imbalanceStep, hubWrench; the model has one block per stage and calls the same functions (ADR-0005 D33 as amended by #151).
%   Motor dcMotor and ESC governor (always together) read the speed and the propeller torque at the start of the step.
%   Here that torque comes from this step's env; the model and run_loop delay the torque of the previous step, so there
%   its env is one step (0.25 ms) older. Rotor_body momentum reads the speed at the start of the step too.
%   Each stage checks what it reads, so the model has the same checks.
%   Error ids: propulsion:input, propulsion:params.
    startSpeed = NaN(12, 1);
    startTorque = NaN(12, 1);
    checkRotorParameters(p_rotor, p_propulsion);
    checkMotorEscPair(p_propulsion.level);
    dcMotor = p_propulsion.level.motor == propulsion.MotorModel.dcMotor;
    if dcMotor || p_propulsion.level.rotor_body == propulsion.RotorBodyModel.momentum
        if ~isstruct(s) || ~isequal(size(s), [1 12]) || ~isfield(s, "omega_rad_s")
            error("propulsion:input", "s must be the 1x12 state of propulsion.rotorArrayStepInit.");
        end
        for i = 1:numel(p_rotor)
            startSpeed(i) = s(i).omega_rad_s;
        end
    end
    if dcMotor
        [~, startTorque] = propulsion.propellerStep(startSpeed, env, p_rotor, p_propulsion);
    end
    [reference, duty, s] = propulsion.escStep(omega_ref_rad_s, startSpeed, s, power, p_rotor, p_propulsion, dt);
    [shaftReference, motorCurrent, batteryCurrent, temperature] = propulsion.motorElectricalStep(reference, duty, ...
        startSpeed, s, power, p_rotor, p_propulsion);
    [speed, angle, s] = propulsion.motorMechanicalStep(shaftReference, duty, startTorque, s, power, p_rotor, p_propulsion, dt);
    [thrust, torque, drag, rolling, valid] = propulsion.propellerStep(speed, env, p_rotor, p_propulsion);
    thrust = propulsion.groundEffectStep(thrust, env, p_rotor, p_propulsion);
    valid = propulsion.vortexRingStep(speed, env, valid, p_rotor, p_propulsion);
    imbalance = propulsion.imbalanceStep(speed, angle, p_rotor, p_propulsion);
    rotor_wrench = propulsion.hubWrench(thrust, torque, drag, rolling, imbalance, speed, startSpeed, env, p_rotor, p_propulsion, dt);
    rotor_telemetry = struct("rotor_speed_rad_s", speed, "rotor_thrust_n", thrust, "motor_current_a", motorCurrent, ...
        "battery_current_a", batteryCurrent, "esc_duty", duty, "winding_temperature_degc", temperature, ...
        "propeller_model_valid", valid);
end
