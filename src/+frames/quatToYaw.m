function yaw = quatToYaw(q)
%QUATTOYAW Yaw (heading, rad, -pi to pi) of an attitude quaternion [w;x;y;z] (body -> world): atan2(R21, R11).
%   q must be unit length, as for frames.quatToDcm. The yaw of the ZYX Euler angles, undefined at pitch +-90 deg.
    R = frames.quatToDcm(q);
    yaw = atan2(R(2, 1), R(1, 1));
end
