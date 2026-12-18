function thrust_N = staticMotorThrust(cmd, params)
%STATICMOTORTHRUST Steady-state thrust per motor from the normalised command (no motor dynamics).
%   thrust_N = plant.staticMotorThrust(cmd, params) maps cmd [any size, 0..1] to thrust [N, same size]:
%   speed = motor_speed_min_rad_s + cmd*(motor_speed_max_rad_s - motor_speed_min_rad_s) [rad/s],
%   thrust = motor_thrust_coeff_n_s2 * speed^2. cmd is the armed normalised command: cmd = 0 is the idle floor
%   kF*speed_min^2 (0.19 N per motor for the x500), not zero thrust; a disarmed motor (0 N) is outside this map.
%   The inverse (needed by the allocator) is cmd = (sqrt(thrust/coefficient) - speed_min)/(speed_max - speed_min),
%   defined for thrust >= kF*speed_min^2.
%   Error ids: plant:type, plant:nonfinite, plant:range, plant:params.
    if ~isa(cmd, "double") || ~isreal(cmd) || issparse(cmd)
        error("plant:type", "cmd must be a real double array.");
    end
    if ~all(isfinite(cmd), "all")
        error("plant:nonfinite", "cmd must be finite.");
    end
    if any(cmd < 0 | cmd > 1, "all")
        error("plant:range", "cmd must be in [0, 1].");
    end
    names = ["motor_thrust_coeff_n_s2", "motor_speed_min_rad_s", "motor_speed_max_rad_s"];
    if ~isstruct(params) || ~isscalar(params) || ~all(isfield(params, names))
        error("plant:params", "params must contain %s.", strjoin(names, ", "));
    end
    kF = params.motor_thrust_coeff_n_s2;
    w0 = params.motor_speed_min_rad_s;
    w1 = params.motor_speed_max_rad_s;
    for v = {kF, w0, w1}
        if ~isa(v{1}, "double") || ~isreal(v{1}) || issparse(v{1}) || ~isscalar(v{1}) || ~isfinite(v{1})
            error("plant:params", "motor thrust fields must be finite real scalar doubles.");
        end
    end
    if ~(kF > 0) || ~(w0 >= 0) || ~(w1 > w0)
        error("plant:params", "need motor_thrust_coeff_n_s2 > 0 and 0 <= motor_speed_min_rad_s < motor_speed_max_rad_s.");
    end
    thrust_N = kF * (w0 + cmd * (w1 - w0)).^2;
end
