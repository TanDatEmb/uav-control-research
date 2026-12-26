function q = attitude_from_angles(roll, pitch, yaw)
%ATTITUDE_FROM_ANGLES Attitude quaternion of three angles in degrees, equation (5) of docs/live/math_frames.m.
    turn = @(axis, angle) frames.quatFromRotationVector(axis * frames.degToRad(angle));
    q = frames.quatMultiply(turn([0; 0; 1], yaw), frames.quatMultiply(turn([0; 1; 0], pitch), turn([1; 0; 0], roll)));
end
