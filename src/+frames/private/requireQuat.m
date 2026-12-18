function requireQuat(q, name)
%REQUIREQUAT Error unless q is a finite real double 4x1 quaternion.
%   Error ids: frames:type (class or complex), frames:size, frames:nonfinite.
    if ~isa(q, "double") || ~isreal(q)
        error("frames:type", "%s must be a real double (cast single data first).", name);
    end
    if ~isequal(size(q), [4 1])
        error("frames:size", "%s must be a 4x1 quaternion [w;x;y;z].", name);
    end
    if ~all(isfinite(q))
        error("frames:nonfinite", "%s must be finite.", name);
    end
end
