function q = quatFromTwoVectors(src, dst)
%QUATFROMTWOVECTORS Shortest-arc unit quaternion [w;x;y;z] rotating the direction src onto the direction dst.
%   q = frames.quatFromTwoVectors(src, dst), finite real 3x1 doubles, neither zero, any length (both are normalised
%   first, so the result depends on the directions only; PX4 passes unit vectors). Mirrors PX4
%   v1.18.0 matrix::Quaternion(src, dst, eps = 1e-5): half-way solution q = [src.dst + |src||dst|; src x dst]
%   normalised; for (nearly) opposite vectors (|src x dst| < eps and src.dst < 0) a 180 degree rotation about
%   src x e, with e the unit axis of the smallest |src| component (z when two are equal, y before x on a tie of
%   the first two as in the C++ comparisons).
%   Error ids: frames:type, frames:size, frames:nonfinite, frames:zeroNorm.
    requireVec3(src, "src");
    requireVec3(dst, "dst");
    if norm(src) == 0 || norm(dst) == 0
        error("frames:zeroNorm", "src and dst must not be zero vectors.");
    end
    src = src / norm(src);
    dst = dst / norm(dst);
    cr = cross(src, dst);
    d = dot(src, dst);
    if norm(cr) < 1e-5 && d < 0
        a = abs(src);
        if a(1) < a(2)
            if a(1) < a(3)
                e = [1; 0; 0];
            else
                e = [0; 0; 1];
            end
        else
            if a(2) < a(3)
                e = [0; 1; 0];
            else
                e = [0; 0; 1];
            end
        end
        w = 0;
        cr = cross(src, e);
    else
        w = d + 1;   % |src| |dst| = 1 after the normalisation
    end
    q = [w; cr];
    q = q / norm(q);
end
