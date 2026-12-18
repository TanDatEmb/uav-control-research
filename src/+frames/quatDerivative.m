function dq = quatDerivative(q, omegaBody)
%QUATDERIVATIVE Time derivative of q (body -> world) for a body rate omegaBody (3x1, FRD, rad/s).
%   dq/dt = 0.5 * q (x) [0; omegaBody]. Does not normalise q or dq.
    if ~isa(omegaBody, "double") || ~isreal(omegaBody) || ~isequal(size(omegaBody), [3 1])
        error("frames:size", "omegaBody must be a real double 3x1.");
    end
    dq = 0.5 * frames.quatMultiply(q, [0; omegaBody]);
end
