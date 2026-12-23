function [rotor_wrench, rotor_telemetry, s] = rotorArrayStep(omega_ref_rad_s, s, env, power, p_rotor, p_propulsion, dt)
%ROTORARRAYSTEP One step of the rotor group: the five stages of ADR-0006 D76 for rotors 1..N, in 12-slot buses.
%   [rotor_wrench, rotor_telemetry, s] = propulsion.rotorArrayStep(omega_ref_rad_s, s, env, power, p_rotor, p_propulsion, dt)
%     omega_ref_rad_s  16x1 double, actuator_outputs.output in rad/s; the first N = numel(p_rotor) are used
%     s                1x12 state from propulsion.rotorArrayStepInit; slots after N are carried unchanged
%     env, power       RotorEnvironment and PowerBus buses (env is read by every propeller level above gzHover, power by no level yet)
%     p_rotor          1xN struct array (config/vehicle/rotor_params.m), N = CA_ROTOR_COUNT <= 12
%     p_propulsion     non-tunable levels, switches and shared constants (see propulsion.rotorStep, the scalar reference)
%     dt               s, > 0 (0.25 ms in the plant rate group)
%   rotor_wrench: RotorWrench bus (force_frd_n, moment_frd_nm, 3x12; column i acts at hub i, plant.wrenchSum sums it).
%   rotor_telemetry: RotorTelemetry bus (12x1 fields). Slots after N are NaN in numeric fields and false in
%   propeller_model_valid (ADR-0005 D35). Stages: escStep, motorElectricalStep, motorMechanicalStep, propellerStep,
%   hubWrench; the model has one block per stage and calls the same functions (ADR-0005 D33 as amended by #151).
%   Each stage checks what it reads, so the model has the same checks.
%   Error ids: propulsion:input, propulsion:params.
    [reference, duty] = propulsion.escStep(omega_ref_rad_s, p_rotor, p_propulsion);
    [shaftReference, motorCurrent, batteryCurrent, temperature] = propulsion.motorElectricalStep(reference, s, power, ...
        p_rotor, p_propulsion);
    [speed, s] = propulsion.motorMechanicalStep(shaftReference, s, p_rotor, p_propulsion, dt);
    [thrust, torque, drag, rolling, valid] = propulsion.propellerStep(speed, env, p_rotor, p_propulsion);
    rotor_wrench = propulsion.hubWrench(thrust, torque, drag, rolling, p_rotor, p_propulsion);
    rotor_telemetry = struct("rotor_speed_rad_s", speed, "rotor_thrust_n", thrust, "motor_current_a", motorCurrent, ...
        "battery_current_a", batteryCurrent, "esc_duty", duty, "winding_temperature_degc", temperature, ...
        "propeller_model_valid", valid);
end
