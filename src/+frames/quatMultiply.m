function r = quatMultiply(p, q)
%QUATMULTIPLY Hamilton product p (x) q of quaternions [w;x;y;z] (4x1). Not commutative.
%   If p rotates frame B to A and q rotates C to B, then p (x) q rotates C to A (ADR-0001 D3).
    requireQuat(p, "p");
    requireQuat(q, "q");
    pv = p(2:4);
    qv = q(2:4);
    r = [p(1) * q(1) - dot(pv, qv); p(1) * qv + q(1) * pv + cross(pv, qv)];
end
