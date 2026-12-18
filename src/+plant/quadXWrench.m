function [forceBody, torqueBody] = quadXWrench(motorThrust_N, params)
%QUADXWRENCH Body-frame force and torque of four Quad X rotors (ADR-0001).
%   [forceBody, torqueBody] = plant.quadXWrench(motorThrust_N, params) maps non-negative motor
%   thrusts motorThrust_N [4x1, N, >= 0] to net body force forceBody [3x1, N, FRD] and net body
%   torque torqueBody [3x1, N m, FRD].
%   Uses params.motor_pos_frd_m [3x4, m, FRD], params.motor_spin_dir [1x4, +1 CCW / -1 CW seen
%   from above], and params.yaw_torque_per_thrust_m [N m / N, >= 0]. Thrust acts along body -z;
%   a CCW propeller (+1) reacts with +z yaw torque on the body.
%   Error ids: plant:type, plant:size, plant:nonfinite, plant:thrust, plant:params.
    requireVector(motorThrust_N, [4 1], "motorThrust_N");
    if any(motorThrust_N < 0)
        error("plant:thrust", "motorThrust_N must be non-negative.");
    end
    [pos, spin, kYaw] = validateQuadXParams(params);

    % Each motor contributes [0; 0; -T_i] at r_i = pos(:, i): r_i x [0; 0; -T_i] = [-y_i*T_i; x_i*T_i; 0].
    forceBody = [0; 0; -sum(motorThrust_N)];
    torqueBody = [-pos(2, :) * motorThrust_N; ...
                   pos(1, :) * motorThrust_N; ...
                   kYaw * (spin * motorThrust_N)];
end
