function [q_d, thrust_body] = thrustToAttitude(thr_sp, yaw_sp)
%THRUSTTOATTITUDE Attitude and collective thrust setpoint of a thrust vector (ControlMath::thrustToAttitude, PX4 v1.18.0).
%   [q_d, thrust_body] = ctrl.thrustToAttitude(thr_sp, yaw_sp)
%     thr_sp       3x1 normalised thrust vector in NED (hover is [0; 0; -hover_thrust])
%     yaw_sp       rad, heading setpoint
%   q_d            4x1 [w x y z] FRD to NED (frames.quatFromBodyZYaw of -thr_sp; w >= 0, PX4 does not fix the sign)
%   thrust_body    3x1 [0; 0; -norm(thr_sp)], FRD
%   Error id: ctrl:input.
%   Doc: docs/live/math_control.m#thrust_to_attitude
    if ~isa(thr_sp, "double") || ~isreal(thr_sp) || ~isequal(size(thr_sp), [3 1]) || ~all(isfinite(thr_sp))
        error("ctrl:input", "thr_sp must be a finite real 3x1 double.");
    end
    if ~isa(yaw_sp, "double") || ~isreal(yaw_sp) || ~isscalar(yaw_sp) || ~isfinite(yaw_sp)
        error("ctrl:input", "yaw_sp must be a finite real double scalar.");
    end
    q_d = frames.quatFromBodyZYaw(-thr_sp, yaw_sp);
    thrust_body = [0; 0; -vecNorm(thr_sp)];
end
