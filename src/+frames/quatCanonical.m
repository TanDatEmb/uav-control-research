function q = quatCanonical(q)
%QUATCANONICAL Sign-fixed form of a quaternion [w;x;y;z]: the first component larger than FLT_EPSILON is made positive.
%   q = frames.quatCanonical(q), finite real 4x1 double. Mirrors PX4 v1.18.0 matrix::Quaternion::canonical() verbatim:
%   loop over the components in the order w, x, y, z; the first with abs(q(i)) > FLT_EPSILON decides and q is multiplied by
%   its sign; if none exceeds FLT_EPSILON q is returned unchanged. So q and -q give one result, and a scalar part below
%   FLT_EPSILON (a half turn, e.g. w = 6e-17 for pi about x) is skipped in favour of the first vector component above it.
%   The result can therefore have a scalar part below zero, never below -FLT_EPSILON.
%   Error ids: frames:type, frames:size, frames:nonfinite.
    requireQuat(q, "q");
    for i = 1:4
        if abs(q(i)) > double(eps("single"))
            if q(i) < 0
                q = -q;
            end
            return
        end
    end
end
