function [rotor_wrench, rotor_telemetry, s] = rotorArrayStep(omega_ref_rad_s, s, env, power, p_rotor, p_propulsion, dt)
%ROTORARRAYSTEP One step of the rotor group: propulsion.rotorStep for rotors 1..N, packed into 12-slot buses.
%   [rotor_wrench, rotor_telemetry, s] = propulsion.rotorArrayStep(omega_ref_rad_s, s, env, power, p_rotor, p_propulsion, dt)
%     omega_ref_rad_s  16x1 double, actuator_outputs.output in rad/s; the first N = numel(p_rotor) are used
%     s                1x12 state from propulsion.rotorArrayStepInit; slots after N are carried unchanged
%     env, power       RotorEnvironment and PowerBus buses (env is read by propeller gzFull, power by no level yet)
%     p_rotor          1xN struct array (config/vehicle/rotor_params.m), N = CA_ROTOR_COUNT <= 12
%     p_propulsion     non-tunable levels, switches and shared constants (see propulsion.rotorStep)
%     dt               s, > 0 (0.25 ms in the plant rate group)
%   rotor_wrench: RotorWrench bus (force_frd_n, moment_frd_nm, 3x12; column i acts at hub i, plant.wrenchSum sums it).
%   rotor_telemetry: RotorTelemetry bus (12x1 fields). Slots after N are NaN in numeric fields and false in
%   propeller_model_valid (ADR-0005 D35). The model's rotor block calls this function (ADR-0005 D33, fallback A).
%   Error ids: propulsion:input, propulsion:params.
    n = numel(p_rotor);
    checkInputs(omega_ref_rad_s, s, p_rotor, p_propulsion, dt, n);
    if p_propulsion.level.propeller == propulsion.PropellerModel.gzFull
        checkGzFullInputs(env, p_rotor, p_propulsion, n);
    end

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
    for i = 1:n
        if ~finiteScalar(s(i).omega_rad_s)
            error("propulsion:input", "s(1:numel(p_rotor)).omega_rad_s must be finite real double scalars.");
        end
    end
    if ~isa(dt, "double") || ~isscalar(dt) || ~isreal(dt) || ~isfinite(dt) || dt <= 0
        error("propulsion:input", "dt must be a finite positive double scalar.");
    end
    if ~isstruct(pp) || ~isscalar(pp) || ~isfield(pp, "level") || ~isfield(pp, "time_constant_up_s") ...
            || ~isfield(pp, "time_constant_down_s") || ~isfield(pp, "SIM_GZ_EC_MAX") ...
            || ~isfield(pp, "motor_thrust_coeff_n_s2") || ~isfield(pp, "rotor_moment_coeff_nm_s2")
        error("propulsion:params", "p_propulsion needs level, time_constant_up_s, time_constant_down_s, SIM_GZ_EC_MAX, " + ...
            "motor_thrust_coeff_n_s2, rotor_moment_coeff_nm_s2 (config/vehicle/rotor_params.m).");
    end
    if ~isa(pp.level.propeller, "propulsion.PropellerModel") || ~isscalar(pp.level.propeller)
        error("propulsion:params", "p_propulsion.level.propeller must be a propulsion.PropellerModel member.");
    end
    if ~isfield(pp, "ground_effect") || ~isfield(pp, "vortex_ring") || ~isfield(pp, "imbalance") ...
            || ~isfield(pp, "winding_inductance") || ~isfield(pp, "winding_temperature") ...
            || ~logicalScalar(pp.ground_effect) || ~logicalScalar(pp.vortex_ring) || ~logicalScalar(pp.imbalance) ...
            || ~logicalScalar(pp.winding_inductance) || ~logicalScalar(pp.winding_temperature)
        error("propulsion:params", "p_propulsion needs the logical scalar switches of ADR-0005 D38.");
    end
    if ~(finiteScalar(pp.time_constant_up_s) && pp.time_constant_up_s > 0 && finiteScalar(pp.time_constant_down_s) ...
            && pp.time_constant_down_s > 0 && finiteScalar(pp.SIM_GZ_EC_MAX) && pp.SIM_GZ_EC_MAX > 0 ...
            && finiteScalar(pp.motor_thrust_coeff_n_s2) && pp.motor_thrust_coeff_n_s2 > 0 ...
            && finiteScalar(pp.rotor_moment_coeff_nm_s2) && pp.rotor_moment_coeff_nm_s2 > 0)
        error("propulsion:params", "The p_propulsion constants must be finite positive real double scalars.");
    end
    for i = 1:n
        pr = p_rotor(i);
        % time_constant_scale > 0; the other scales >= 0 (0 models a failed rotor)
        if ~(finiteScalar(pr.time_constant_scale) && pr.time_constant_scale > 0 && finiteScalar(pr.thrust_scale) ...
                && pr.thrust_scale >= 0 && finiteScalar(pr.torque_scale) && pr.torque_scale >= 0 ...
                && finiteScalar(pr.omega_max_scale) && pr.omega_max_scale >= 0 && finiteScalar(pr.spin_dir) ...
                && abs(pr.spin_dir) == 1 && isa(pr.axis_frd, "double") && isequal(size(pr.axis_frd), [3 1]) ...
                && all(isfinite(pr.axis_frd)))
            error("propulsion:params", "p_rotor(%d): scales finite (time_constant_scale > 0, others >= 0), " + ...
                "spin_dir +-1, axis_frd finite 3x1.", i);
        end
    end
end

function checkGzFullInputs(env, p_rotor, pp, n)
    % What only propeller gzFull reads: its two coefficients, the air data, the hub positions, and a unit axis for the
    % in-plane projection.
    if ~isfield(pp, "rotor_drag_coeff_n_s2_m") || ~isfield(pp, "rolling_moment_coeff_nm_s2_m")
        error("propulsion:params", "Propeller gzFull needs rotor_drag_coeff_n_s2_m and rolling_moment_coeff_nm_s2_m.");
    end
    if ~(finiteScalar(pp.rotor_drag_coeff_n_s2_m) && pp.rotor_drag_coeff_n_s2_m >= 0 ...
            && finiteScalar(pp.rolling_moment_coeff_nm_s2_m) && pp.rolling_moment_coeff_nm_s2_m >= 0)
        error("propulsion:params", "The propeller gzFull coefficients must be finite real double scalars >= 0.");
    end
    if ~finiteVector(env.air_velocity_frd_m_s) || ~finiteVector(env.body_rates_frd_rad_s)
        error("propulsion:input", "env.air_velocity_frd_m_s and env.body_rates_frd_rad_s must be finite real 3x1 doubles.");
    end
    for i = 1:n
        if ~finiteVector(p_rotor(i).position_frd_m) || ~finiteVector(p_rotor(i).axis_frd) ...
                || abs(sum(p_rotor(i).axis_frd .^ 2) - 1) > 1e-9
            error("propulsion:params", "p_rotor(%d): position_frd_m finite 3x1, axis_frd a unit vector.", i);
        end
    end
end

function ok = finiteVector(x)
    ok = isa(x, "double") && isreal(x) && isequal(size(x), [3 1]) && all(isfinite(x));
end

function ok = logicalScalar(x)
    ok = islogical(x) && isscalar(x);
end

function ok = finiteScalar(x)
    ok = isa(x, "double") && isscalar(x) && isreal(x) && isfinite(x);
end
