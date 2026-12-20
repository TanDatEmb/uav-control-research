function x = pxParam(p, name)
%PXPARAM One PX4 parameter (or scenario value) from a struct: a finite real double scalar, not negative.
%   Error id: ctrl:params.
    if ~isstruct(p) || ~isscalar(p) || ~isfield(p, name)
        error("ctrl:params", "p must be a scalar struct with %s.", name);
    end
    x = p.(name);
    if ~isa(x, "double") || ~isscalar(x) || ~isreal(x) || ~isfinite(x) || x < 0
        error("ctrl:params", "%s must be a finite real double scalar, not negative.", name);
    end
end
