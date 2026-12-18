function dq = quatDerivative(q, omegaBody)
%QUATDERIVATIVE Time derivative of q (body -> world) for a body rate omegaBody (3x1, FRD, rad/s).
%   dq/dt = 0.5 * q (x) [0; omegaBody]. Does not normalise q or dq, so a non-unit q gives a
%   proportionally scaled dq.
    requireVec3(omegaBody, "omegaBody");
    dq = 0.5 * frames.quatMultiply(q, [0; omegaBody]);
end
