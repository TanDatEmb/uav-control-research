function R = quatToDcm(q)
%QUATTODCM Rotation matrix R of a unit quaternion q (body -> world): v_world = R * v_body.
%   q must be unit length; it is not normalised here (the caller owns normalisation).
    requireQuat(q, "q");
    w = q(1); x = q(2); y = q(3); z = q(4);
    R = [1 - 2*(y^2 + z^2),  2*(x*y - w*z),      2*(x*z + w*y); ...
         2*(x*y + w*z),      1 - 2*(x^2 + z^2),  2*(y*z - w*x); ...
         2*(x*z - w*y),      2*(y*z + w*x),      1 - 2*(x^2 + y^2)];
end
