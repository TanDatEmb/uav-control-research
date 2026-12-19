function qs = quatScaleYaw(qYaw, weight)
%QUATSCALEYAW Yaw-weighted quaternion [cos(w acos(q_w)); 0; 0; sin(w asin(q_z))] of a delta quaternion.
%   qs = frames.quatScaleYaw(qYaw, weight): qYaw 4x1 [w;x;y;z] (the yaw part of an attitude error), weight a finite real
%   scalar (MC_YAW_WEIGHT after its [0, 1] clamp). Mirrors AttitudeControl::update() in PX4 v1.18.0: q_w and q_z are
%   constrained to [-1, 1], the tilt components are ignored, and the result is deliberately not renormalised (PX4 multiplies
%   it onto the reduced attitude as is).
%   Error ids: frames:type, frames:size, frames:nonfinite.
    requireQuat(qYaw, "qYaw");
    if ~isa(weight, "double") || ~isreal(weight)
        error("frames:type", "weight must be a real double.");
    end
    if ~isscalar(weight)
        error("frames:size", "weight must be a scalar.");
    end
    if ~isfinite(weight)
        error("frames:nonfinite", "weight must be finite.");
    end
    w = min(max(qYaw(1), -1), 1);
    z = min(max(qYaw(4), -1), 1);
    qs = [cos(weight * acos(w)); 0; 0; sin(weight * asin(z))];
end
