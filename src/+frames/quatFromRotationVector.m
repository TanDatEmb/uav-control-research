function q = quatFromRotationVector(v)
%QUATFROMROTATIONVECTOR Unit quaternion [w;x;y;z] of the rotation by |v| rad about the axis v / |v|.
%   q = frames.quatFromRotationVector(v) with v a finite real 3x1 double (rad). Mirrors PX4 v1.18.0
%   matrix::Quaternion(AxisAngle): q = [cos(a/2); axis sin(a/2)] with a = |v|, and the identity for a < 1e-10.
%   Error ids: frames:type, frames:size, frames:nonfinite.
    requireVec3(v, "v");
    angle = norm(v);
    if angle < 1e-10
        q = [1; 0; 0; 0];
    else
        q = [cos(angle / 2); v / angle * sin(angle / 2)];
    end
end
