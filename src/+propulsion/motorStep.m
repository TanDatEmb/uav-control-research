function [omega_rad_s, thrust_n, s] = motorStep(omega_ref_rad_s, s, p, dt)
%MOTORSTEP One step of the four rotor speeds: first-order lag towards the command, thrust = kF * speed^2.
%   [omega_rad_s, thrust_n, s] = propulsion.motorStep(omega_ref_rad_s, s, p, dt)
%     omega_ref_rad_s  4x1 rotor speed commands, actuator_outputs.output(1:4) in rad/s; SIM_GZ_EC_DIS (0) disarmed
%     s                state from propulsion.motorStepInit (s.omega_rad_s, 4x1), returned updated
%     p                struct: time_constant_up_s, time_constant_down_s (s, > 0), SIM_GZ_EC_MAX (rad/s, > 0),
%                      motor_thrust_coeff_n_s2 (N s^2/rad^2, > 0); from config/vehicle/motor_params.m and
%                      config/vehicle/rigid_body_params.m
%     dt               s, > 0 (0.25 ms in the plant rate group)
%   Mirrors gz-sim MulticopterMotorModel with velocity-type commands (PX4-gazebo-models x500, time constants
%   0.0125 s up and 0.025 s down):
%     omega_next = ref + (omega - ref) * exp(-dt / tau),  tau = tau_up if ref > omega else tau_down,
%     then clamped to [0, SIM_GZ_EC_MAX]; thrust = kF * omega_next^2.
%   The clamp acts on the speed after the lag (issue #50); a command outside [0, SIM_GZ_EC_MAX] therefore reaches the
%   clamp early, and the state stays clamped (no wind-up). alloc.motorOutput keeps the command inside the range, so
%   in the loop this only matters for direct callers. Exact for a constant command at any dt. The normalised-to-rad/s map (THR_MDL_FAC inverse, SIM_GZ_EC_MIN/MAX)
%   is in alloc.motorOutput; the 2 ms command delay is a Unit Delay in the model, not here.
%   Error ids: propulsion:input, propulsion:params.
    checkInputs(omega_ref_rad_s, s, p, dt);
    omega = s.omega_rad_s;
    tau = p.time_constant_down_s * ones(4, 1);
    tau(omega_ref_rad_s > omega) = p.time_constant_up_s;
    omega = omega_ref_rad_s + (omega - omega_ref_rad_s) .* exp(-dt ./ tau);
    omega_rad_s = min(max(omega, 0), p.SIM_GZ_EC_MAX);
    thrust_n = p.motor_thrust_coeff_n_s2 * omega_rad_s .^ 2;
    s.omega_rad_s = omega_rad_s;
end

function checkInputs(ref, s, p, dt)
    if ~isa(ref, "double") || ~isreal(ref) || ~isequal(size(ref), [4 1]) || ~all(isfinite(ref))
        error("propulsion:input", "omega_ref_rad_s must be a finite real 4x1 double.");
    end
    if ~isstruct(s) || ~isscalar(s) || ~isfield(s, "omega_rad_s") || ~isa(s.omega_rad_s, "double") ...
            || ~isreal(s.omega_rad_s) || ~isequal(size(s.omega_rad_s), [4 1]) || ~all(isfinite(s.omega_rad_s))
        error("propulsion:input", "s must come from propulsion.motorStepInit (finite real 4x1 double omega_rad_s).");
    end
    if ~isa(dt, "double") || ~isscalar(dt) || ~isreal(dt) || ~isfinite(dt) || dt <= 0
        error("propulsion:input", "dt must be a finite positive double scalar.");
    end
    if ~isstruct(p) || ~isscalar(p) || ~isfield(p, "time_constant_up_s") || ~isfield(p, "time_constant_down_s") ...
            || ~isfield(p, "SIM_GZ_EC_MAX") || ~isfield(p, "motor_thrust_coeff_n_s2")
        error("propulsion:params", "p needs time_constant_up_s, time_constant_down_s, SIM_GZ_EC_MAX, motor_thrust_coeff_n_s2.");
    end
    if ~positiveScalar(p.time_constant_up_s) || ~positiveScalar(p.time_constant_down_s) ...
            || ~positiveScalar(p.SIM_GZ_EC_MAX) || ~positiveScalar(p.motor_thrust_coeff_n_s2)
        error("propulsion:params", "All motor parameters must be finite positive real double scalars.");
    end
end

function ok = positiveScalar(x)
    ok = isa(x, "double") && isscalar(x) && isreal(x) && isfinite(x) && x > 0;
end
