function v = rotateWorldToBody(q, vWorld)
%ROTATEWORLDTOBODY Express a 3x1 vector given in the world frame (NED) in the body frame (FRD).
    if ~isa(vWorld, "double") || ~isreal(vWorld) || ~isequal(size(vWorld), [3 1])
        error("frames:size", "Vector must be a real double 3x1.");
    end
    v = frames.quatToDcm(q)' * vWorld;
end
