function [force, torque] = contactWrenchCore(x, feet, k, c, ramp, groundZ)
%CONTACTWRENCHCORE Unvalidated ground-contact force and torque (internal helper, evaluated per RK4 stage).
%   See plant.contactWrench for the model. x is the 13x1 state; feet [3xN m, FRD]; k [N/m]; c [N s/m];
%   ramp [m]; groundZ [m, NED]. The body-to-world rotation R_wb comes from frames.quatToDcm once per call
%   (v_world = R_wb * v_body, as in rigidBodyDerivativeCore); only its third row is used here, to take the
%   vertical components. q is used as given, not normalised: the RK4 stage quaternion is off unit length
%   by O((dt*w)^2), which only perturbs the stage value of a smooth extension of the dynamics (same as
%   the free-flight derivative), so the fourth order is kept.
    R = frames.quatToDcm(x(7:10));
    r = feet;
    zFoot = x(3) + R(3, :) * r;                                          % 1xN, foot height (down positive)
    vFoot = x(6) + R(3, :) * cross(x(11:13) * ones(1, size(r, 2)), r, 1);  % 1xN, foot down speed
    depth = zFoot - groundZ;
    u = min(max(depth / ramp, 0, "includenan"), 1, "includenan");
    normal = max(0, k * depth + c * (u .^ 2 .* (3 - 2 * u)) .* vFoot, "includenan");   % 1xN up force; 0 for depth <= 0 (u = 0)
    up = -R(3, :)';                                                     % world up (-z) in the body frame
    force = up * sum(normal);
    torque = cross(r * normal', up, 1);                                    % sum of r_i x (up * Fn_i)
end
