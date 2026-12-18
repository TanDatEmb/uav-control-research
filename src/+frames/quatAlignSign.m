function q = quatAlignSign(q, qRef)
%QUATALIGNSIGN Flip the sign of q where that brings it closer to qRef (q and -q are one rotation).
%   q is 4xN, qRef is 4x1 or 4xN (real double, finite; a NaN in a log series is an error, not a
%   silent keep). A column is flipped only if ||q + qRef|| < ||q - qRef||, i.e. when q'*qRef < 0;
%   an exactly orthogonal pair is kept. Use before comparing quaternions.
    if ~isa(q, "double") || ~isreal(q) || ~isa(qRef, "double") || ~isreal(qRef)
        error("frames:type", "q and qRef must be real double (cast single data first).");
    end
    if ~ismatrix(q) || ~ismatrix(qRef) || size(q, 1) ~= 4 || size(qRef, 1) ~= 4 ...
            || ~(size(qRef, 2) == 1 || size(qRef, 2) == size(q, 2))
        error("frames:size", "q must be 4xN and qRef 4x1 or 4xN (2-D).");
    end
    if ~all(isfinite(q), "all") || ~all(isfinite(qRef), "all")
        error("frames:nonfinite", "q and qRef must be finite.");
    end
    flip = sum(q .* qRef, 1) < 0;
    q(:, flip) = -q(:, flip);
end
