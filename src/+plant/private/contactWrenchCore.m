function [force, torque] = contactWrenchCore(x, feet, k, c, ramp, groundZ)
%CONTACTWRENCHCORE Unvalidated ground-contact force and torque (internal helper, evaluated per RK4 stage).
%   See plant.contactWrench for the model. x is the 13x1 state; feet [3xN m, FRD]; k [N/m]; c [N s/m];
%   ramp [m]; groundZ [m, NED]. Every frame conversion goes through frames.rotateBodyToWorld and
%   frames.rotateWorldToBody (ADR-0001, rule 8). q is used as given, not normalised: the RK4 stage
%   quaternion is off unit length by O((dt*w)^2), which only perturbs the stage value of a smooth extension
%   of the dynamics (same as the free-flight derivative), so the fourth order is kept.
    q = x(7:10);
    w = x(11:13);
    n = size(feet, 2);
    depth = zeros(1, n);
    vDown = zeros(1, n);
    for i = 1:n
        r = feet(:, i);
        pWorld = frames.rotateBodyToWorld(q, r);                  % foot offset from the centre, NED
        vWorld = frames.rotateBodyToWorld(q, cross(w, r));        % foot velocity from rotation, NED
        depth(i) = x(3) + pWorld(3) - groundZ;                    % down positive
        vDown(i) = x(6) + vWorld(3);
    end
    u = min(max(depth / ramp, 0, "includenan"), 1, "includenan");
    normal = max(0, k * depth + c * (u .^ 2 .* (3 - 2 * u)) .* vDown, "includenan");   % 1xN up force; 0 for depth <= 0 (u = 0)
    force = frames.rotateWorldToBody(q, [0; 0; -sum(normal)]);    % up (-z NED) in the body frame
    torque = cross(feet * normal', frames.rotateWorldToBody(q, [0; 0; -1]), 1);  % sum of r_i x (up * Fn_i)
end
