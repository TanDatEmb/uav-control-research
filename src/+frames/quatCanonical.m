function q = quatCanonical(q)
%QUATCANONICAL Sign-fixed form of a quaternion [w;x;y;z]: the scalar part is non-negative (q and -q are one attitude).
%   q = frames.quatCanonical(q), finite real 4x1 double. As PX4 v1.18.0 matrix::Quaternion::canonical() for w ~= 0.
%   Deliberate difference: for w == 0 exactly (a half turn) PX4 keeps the sign it was given, so q and -q give opposite
%   results; here the first nonzero vector component is made positive, so both give the same one. An all-zero quaternion
%   is returned unchanged.
%   Error ids: frames:type, frames:size, frames:nonfinite.
    requireQuat(q, "q");
    if q(1) < 0
        q = -q;
    elseif q(1) == 0
        if q(2) ~= 0
            lead = q(2);
        elseif q(3) ~= 0
            lead = q(3);
        else
            lead = q(4);
        end
        if lead < 0
            q = -q;
        end
    end
end
