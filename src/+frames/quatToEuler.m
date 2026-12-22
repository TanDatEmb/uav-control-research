function angles = quatToEuler(q)
%QUATTOEULER ZYX Euler angles [roll; pitch; yaw] (rad) of attitude quaternions [w;x;y;z] (body -> world), one per column.
%   angles = frames.quatToEuler(q) takes q as 4xN (N >= 1, unit length, as for frames.quatToDcm) and returns 3xN:
%   roll in -pi..pi, pitch in -pi/2..pi/2, yaw in -pi..pi (yaw equals frames.quatToYaw). Roll and yaw are not
%   defined at pitch +-90 deg. For plots and logs; control code uses quaternions.
%   A column with a NaN gives NaN in all three angles (log gaps stay gaps). Error id: frames:type.
    if ~isa(q, "double") || ~isreal(q) || size(q, 1) ~= 4 || ~ismatrix(q) || size(q, 2) < 1
        error("frames:type", "q must be a real double 4xN array, N >= 1.");
    end
    w = q(1, :); x = q(2, :); y = q(3, :); z = q(4, :);
    roll = atan2(2 * (w .* x + y .* z), 1 - 2 * (x .^ 2 + y .^ 2));
    pitch = asin(max(-1, min(1, 2 * (w .* y - z .* x), "includenan"), "includenan"));   % NaN stays NaN
    yaw = atan2(2 * (w .* z + x .* y), 1 - 2 * (y .^ 2 + z .^ 2));
    angles = [roll; pitch; yaw];
end
