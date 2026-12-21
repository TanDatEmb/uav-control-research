function [rotor_wrench, rotor_telemetry, s] = rotorArrayStep(omega_ref_rad_s, s, env, power, p_rotor, p_propulsion, dt)
%ROTORARRAYSTEP One step of the rotor group: propulsion.rotorStep for rotors 1..N, packed into 12-slot buses.
%   [rotor_wrench, rotor_telemetry, s] = propulsion.rotorArrayStep(omega_ref_rad_s, s, env, power, p_rotor, p_propulsion, dt)
%     omega_ref_rad_s  16x1 double, actuator_outputs.output in rad/s; the first N = numel(p_rotor) are used
%     s                1x12 state from propulsion.rotorArrayStepInit; slots after N are carried unchanged
%     env, power       RotorEnvironment and PowerBus buses (not read at L0)
%     p_rotor          1xN struct array (config/vehicle/rotor_params.m), N = CA_ROTOR_COUNT <= 12
%     p_propulsion     non-tunable levels, switches and shared constants (see propulsion.rotorStep)
%     dt               s, > 0 (0.25 ms in the plant rate group)
%   rotor_wrench: RotorWrench bus (force_frd_n, moment_frd_nm, 3x12; column i acts at hub i, plant.wrenchSum sums it).
%   rotor_telemetry: RotorTelemetry bus (12x1 fields). Slots after N are NaN in numeric fields and false in
%   propeller_model_valid (ADR-0005 D35). The model's rotor block calls this function (ADR-0005 D33, fallback A).
%   Error ids: propulsion:input, propulsion:params.
    n = numel(p_rotor);
    checkInputs(omega_ref_rad_s, s, p_rotor, p_propulsion, dt, n);

    rotor_wrench = struct("force_frd_n", NaN(3, 12), "moment_frd_nm", NaN(3, 12));
    rotor_telemetry = struct("rotor_speed_rad_s", NaN(12, 1), "rotor_thrust_n", NaN(12, 1), ...
        "motor_current_a", NaN(12, 1), "battery_current_a", NaN(12, 1), "esc_duty", NaN(12, 1), ...
        "winding_temperature_degc", NaN(12, 1), "propeller_model_valid", false(12, 1));
    for i = 1:n
        [y, si] = propulsion.rotorStep(omega_ref_rad_s(i), s(i), env, power, p_rotor(i), p_propulsion, dt);
        s(i) = si;
        rotor_wrench.force_frd_n(:, i) = y.force_frd_n;
        rotor_wrench.moment_frd_nm(:, i) = y.moment_frd_nm;
        rotor_telemetry.rotor_speed_rad_s(i) = y.rotor_speed_rad_s;
        rotor_telemetry.rotor_thrust_n(i) = y.rotor_thrust_n;
        rotor_telemetry.motor_current_a(i) = y.motor_current_a;
        rotor_telemetry.battery_current_a(i) = y.battery_current_a;
        rotor_telemetry.esc_duty(i) = y.esc_duty;
        rotor_telemetry.winding_temperature_degc(i) = y.winding_temperature_degc;
        rotor_telemetry.propeller_model_valid(i) = y.propeller_model_valid;
    end
end

function checkInputs(ref, s, p_rotor, pp, dt, n)
    if ~isstruct(p_rotor) || n < 1 || n > 12
        error("propulsion:params", "p_rotor must be a struct array of 1 to 12 rotors.");
    end
    if ~isa(ref, "double") || ~isreal(ref) || ~isequal(size(ref), [16 1]) || ~all(isfinite(ref(1:n)))
        error("propulsion:input", "omega_ref_rad_s must be a real 16x1 double, finite in the first numel(p_rotor) slots.");
    end
    if ~isstruct(s) || ~isequal(size(s), [1 12]) || ~isfield(s, "omega_rad_s")
        error("propulsion:input", "s must be the 1x12 state of propulsion.rotorArrayStepInit.");
    end
    if ~isa(dt, "double") || ~isscalar(dt) || ~isreal(dt) || ~isfinite(dt) || dt <= 0
        error("propulsion:input", "dt must be a finite positive double scalar.");
    end
    if ~isstruct(pp) || ~isscalar(pp) || ~isfield(pp, "level") || ~isfield(pp, "time_constant_up_s") ...
            || ~isfield(pp, "time_constant_down_s") || ~isfield(pp, "SIM_GZ_EC_MAX") ...
            || ~isfield(pp, "motor_thrust_coeff_n_s2") || ~isfield(pp, "rotor_moment_coeff_n_m_s2")
        error("propulsion:params", "p_propulsion needs level, time_constant_up_s, time_constant_down_s, SIM_GZ_EC_MAX, " + ...
            "motor_thrust_coeff_n_s2, rotor_moment_coeff_n_m_s2 (config/vehicle/rotor_params.m).");
    end
end
