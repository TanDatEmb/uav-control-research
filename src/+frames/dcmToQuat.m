function q = dcmToQuat(R)
%DCMTOQUAT Unit quaternion [w;x;y;z] with w >= 0 of a rotation matrix R (body -> world).
%   R must be a proper rotation (R'*R = I, det = +1). This is not checked and q is not
%   re-normalised: a drifted R gives a non-unit q, a reflection (det = -1) gives garbage.
%   w >= 0 makes the result jump sign when w crosses 0 (180 deg); use quatAlignSign before
%   comparing a trajectory.
%   Shepperd's method: branch on the largest of trace, R11, R22, R33 so the divisor is never small.
    if ~isa(R, "double") || ~isreal(R)
        error("frames:type", "R must be a real double (cast single data first).");
    end
    if ~isequal(size(R), [3 3])
        error("frames:size", "R must be a 3x3 matrix.");
    end
    if ~all(isfinite(R), "all")
        error("frames:nonfinite", "R must be finite.");
    end
    t = trace(R);
    [m, i] = max([t, R(1,1), R(2,2), R(3,3)]);
    s = 2 * sqrt(1 + 2*m - t);   % 4 * (largest component)
    switch i
        case 1
            q = [s/4; (R(3,2) - R(2,3))/s; (R(1,3) - R(3,1))/s; (R(2,1) - R(1,2))/s];
        case 2
            q = [(R(3,2) - R(2,3))/s; s/4; (R(1,2) + R(2,1))/s; (R(1,3) + R(3,1))/s];
        case 3
            q = [(R(1,3) - R(3,1))/s; (R(1,2) + R(2,1))/s; s/4; (R(2,3) + R(3,2))/s];
        otherwise
            q = [(R(2,1) - R(1,2))/s; (R(1,3) + R(3,1))/s; (R(2,3) + R(3,2))/s; s/4];
    end
    if q(1) < 0
        q = -q;
    end
end
