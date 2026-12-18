function v = rotateBodyToWorld(q, vBody)
%ROTATEBODYTOWORLD Express a 3x1 vector given in the body frame (FRD) in the world frame (NED).
    if ~isa(vBody, "double") || ~isreal(vBody) || ~isequal(size(vBody), [3 1])
        error("frames:size", "Vector must be a real double 3x1.");
    end
    v = frames.quatToDcm(q) * vBody;
end
