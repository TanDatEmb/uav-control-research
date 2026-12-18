function q = quatAlignSign(q, qRef)
%QUATALIGNSIGN Flip the sign of q where that brings it closer to qRef (q and -q are one rotation).
%   q is 4xN, qRef is 4x1 or 4xN. A column is flipped only if ||q + qRef|| < ||q - qRef||,
%   i.e. when q'*qRef < 0; an exactly orthogonal pair is kept. Use before comparing quaternions.
    if ~isa(q, "double") || ~isreal(q) || size(q, 1) ~= 4 || ~ismatrix(q) ...
            || ~isa(qRef, "double") || ~isreal(qRef) || size(qRef, 1) ~= 4 ...
            || ~(size(qRef, 2) == 1 || size(qRef, 2) == size(q, 2))
        error("frames:size", "q must be 4xN and qRef 4x1 or 4xN (real double).");
    end
    flip = sum(q .* qRef, 1) < 0;
    q(:, flip) = -q(:, flip);
end
