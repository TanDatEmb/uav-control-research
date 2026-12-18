function [pos, spin, kYaw] = validateQuadXParams(params)
%VALIDATEQUADXPARAMS Validate Quad X motor geometry and yaw-reaction fields of a parameter struct.
%   [pos, spin, kYaw] = validateQuadXParams(params) checks motor_pos_frd_m [m, 3x4 FRD],
%   motor_spin_dir [1x4 of +1/-1], and yaw_torque_per_thrust_m [N m / N, >= 0].
%   Error id: plant:params.
    if ~isstruct(params) || ~isscalar(params)
        error("plant:params", "params must be a scalar struct.");
    end
    if ~isfield(params, "motor_pos_frd_m") || ~isfield(params, "motor_spin_dir") ...
            || ~isfield(params, "yaw_torque_per_thrust_m")
        error("plant:params", ...
            "params must contain motor_pos_frd_m, motor_spin_dir, and yaw_torque_per_thrust_m.");
    end

    pos = params.motor_pos_frd_m;
    if ~isa(pos, "double") || ~isreal(pos) || issparse(pos) || ~isequal(size(pos), [3 4]) || ~all(isfinite(pos), "all")
        error("plant:params", "params.motor_pos_frd_m must be a finite real double 3x4 matrix.");
    end

    spin = params.motor_spin_dir;
    if ~isa(spin, "double") || ~isreal(spin) || issparse(spin) || ~isequal(size(spin), [1 4]) ...
            || ~all(spin == 1 | spin == -1)
        error("plant:params", "params.motor_spin_dir must be a 1x4 real double vector of +1 or -1.");
    end

    kYaw = params.yaw_torque_per_thrust_m;
    if ~isa(kYaw, "double") || ~isreal(kYaw) || issparse(kYaw) || ~isscalar(kYaw) || ~isfinite(kYaw) || ~(kYaw >= 0)
        error("plant:params", ...
            "params.yaw_torque_per_thrust_m must be a finite real non-negative scalar double.");
    end
end
