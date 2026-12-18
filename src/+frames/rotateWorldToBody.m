function v = rotateWorldToBody(q, vWorld)
%ROTATEWORLDTOBODY Express a 3x1 vector given in the world frame (NED) in the body frame (FRD).
%   q is a unit quaternion (body -> world), not normalised here.
    requireVec3(vWorld, "vWorld");
    v = frames.quatToDcm(q)' * vWorld;
end
