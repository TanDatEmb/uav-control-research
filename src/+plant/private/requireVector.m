function requireVector(v, expectedSize, name)
%REQUIREVECTOR Error unless v is a finite real double vector of expectedSize.
%   requireVector(v, expectedSize, name) validates type, size, and finiteness in that order.
%   Error ids: plant:type (class or complex), plant:size, plant:nonfinite.
    if ~isa(v, "double") || ~isreal(v) || issparse(v)
        error("plant:type", "%s must be a real double (cast single data first).", name);
    end
    if ~isequal(size(v), expectedSize)
        error("plant:size", "%s must be a %dx%d vector.", name, expectedSize(1), expectedSize(2));
    end
    if ~all(isfinite(v))
        error("plant:nonfinite", "%s must be finite.", name);
    end
end
