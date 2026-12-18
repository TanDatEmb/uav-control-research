function v = rotateBodyToWorld(q, vBody)
%ROTATEBODYTOWORLD Express a 3x1 vector given in the body frame (FRD) in the world frame (NED).
%   q is a unit quaternion (body -> world), not normalised here.
    requireVec3(vBody, "vBody");
    v = frames.quatToDcm(q) * vBody;
end
