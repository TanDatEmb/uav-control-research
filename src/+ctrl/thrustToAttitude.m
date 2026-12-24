function [q_d, thrust_body] = thrustToAttitude(thr_sp, yaw_sp)
%THRUSTTOATTITUDE Attitude and collective thrust setpoint of a thrust vector (ControlMath::thrustToAttitude, PX4 v1.18.0).
%   [q_d, thrust_body] = ctrl.thrustToAttitude(thr_sp, yaw_sp)
%     thr_sp       3x1 normalised thrust vector in NED (hover is [0; 0; -hover_thrust])
%     yaw_sp       rad, heading setpoint
%   q_d            4x1 [w x y z] FRD to NED (frames.quatFromBodyZYaw of -thr_sp; w >= 0, PX4 does not fix the sign)
%   thrust_body    3x1 [0; 0; -norm(thr_sp)], FRD
%   Error id: ctrl:input.
%   Home:
%     order | 30
%     eq | \hat{\mathbf{b}}_z = -\frac{\mathbf{T}}{\left\|\mathbf{T}\right\|}
%     eq | q_d = q\left(\hat{\mathbf{b}}_z,\; \psi_{sp}\right)
%     eq | \mathbf{T}_b = \left(0,\; 0,\; -\left\|\mathbf{T}\right\|\right)
%     text | The thrust vector $\mathbf{T}$ (NED, normalised) fixes the body z axis, the yaw setpoint fixes the rotation about it. The collective thrust is the length of T along body -z.
%     sym | \mathbf{T} | thrust setpoint vector, NED | 1 | -
%     sym | \psi_{sp} | yaw setpoint | rad | -
%     try | q_d = ctrl.thrustToAttitude([0.1; 0; -0.6], 0.3)
%   Doc: docs/project_home.m#ctrl_thrustToAttitude
    if ~isa(thr_sp, "double") || ~isreal(thr_sp) || ~isequal(size(thr_sp), [3 1]) || ~all(isfinite(thr_sp))
        error("ctrl:input", "thr_sp must be a finite real 3x1 double.");
    end
    if ~isa(yaw_sp, "double") || ~isreal(yaw_sp) || ~isscalar(yaw_sp) || ~isfinite(yaw_sp)
        error("ctrl:input", "yaw_sp must be a finite real double scalar.");
    end
    q_d = frames.quatFromBodyZYaw(-thr_sp, yaw_sp);
    thrust_body = [0; 0; -vecNorm(thr_sp)];
end
