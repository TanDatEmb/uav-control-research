function r = quatNormalize(q)
%QUATNORMALIZE Scale a quaternion (4x1) to unit length. Errors on a zero or non-finite input.
    requireQuat(q, "q");
    n = norm(q);
    if n == 0
        error("frames:zeroNorm", "Cannot normalise a zero quaternion.");
    end
    r = q / n;
end
