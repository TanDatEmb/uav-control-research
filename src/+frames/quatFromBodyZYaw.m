function q = quatFromBodyZYaw(body_z, yaw)
%QUATFROMBODYZYAW Attitude quaternion [w;x;y;z] (w >= 0) whose body z axis points along body_z and whose nose follows yaw.
%   q = frames.quatFromBodyZYaw(body_z, yaw)
%     body_z  3x1 direction of the body z axis in NED (any length; a zero vector counts as level)
%     yaw     rad, heading of the body x axis
%   Rotation construction of ControlMath::bodyzToAttitude (PX4 v1.18.0): body_z with squared norm below FLT_EPSILON gets
%   body_z(3) = 1; y_C = [-sin yaw; cos yaw; 0]; body_x = y_C x body_z, negated when inverted (body_z(3) < 0, the nose
%   stays in front) and [0;0;1] when the axis is horizontal (|body_z(3)| < 1e-6, yaw then unused); body_y = body_z x body_x.
    requireVec3(body_z, "body_z");
    if ~isa(yaw, "double") || ~isreal(yaw)
        error("frames:type", "yaw must be a real double.");
    end
    if ~isscalar(yaw)
        error("frames:size", "yaw must be a scalar.");
    end
    if ~isfinite(yaw)
        error("frames:nonfinite", "yaw must be finite.");
    end
    z = body_z;
    if sum(z .^ 2) < double(eps("single"))
        z(3) = 1;
    end
    z = z / norm(z);
    x = cross([-sin(yaw); cos(yaw); 0], z);
    if z(3) < 0
        x = -x;
    end
    if abs(z(3)) < 1e-6
        x = [0; 0; 1];
    end
    x = x / norm(x);
    q = frames.dcmToQuat([x, cross(z, x), z]);
    q = q / norm(q);   % body x is only nearly normal to z just above the horizontal plane
end
