function requireVec3(v, name)
%REQUIREVEC3 Error unless v is a finite real double 3x1 vector.
%   Error ids: frames:type (class or complex), frames:size, frames:nonfinite.
    if ~isa(v, "double") || ~isreal(v)
        error("frames:type", "%s must be a real double (cast single data first).", name);
    end
    if ~isequal(size(v), [3 1])
        error("frames:size", "%s must be a 3x1 vector.", name);
    end
    if ~all(isfinite(v))
        error("frames:nonfinite", "%s must be finite.", name);
    end
end
