function [force, torque] = contactWrenchCore(x, cp)
%CONTACTWRENCHCORE Unvalidated ground-contact force and torque (internal helper, evaluated per RK4 stage).
%   See plant.contactWrench for the model. x is the 13x1 state, cp the struct of validateContactParams.
%   Every frame conversion goes through frames.rotateBodyToWorld and frames.rotateWorldToBody (ADR-0001,
%   rule 8). q is used as given, not normalised: the RK4 stage quaternion is off unit length by
%   O((dt*w)^2), which only perturbs the stage value of a smooth extension of the dynamics (same as the
%   free-flight derivative), so the fourth order is kept.
    q = x(7:10);
    w = x(11:13);
    n = size(cp.feet, 2);
    depth = zeros(1, n);
    vWorld = zeros(3, n);
    for i = 1:n
        r = cp.feet(:, i);
        pWorld = frames.rotateBodyToWorld(q, r);                  % foot offset from the centre, NED
        depth(i) = x(3) + pWorld(3) - cp.groundZ;                 % down positive
        vWorld(:, i) = x(4:6) + frames.rotateBodyToWorld(q, cross(w, r));   % foot velocity, NED
    end
    u = min(max(depth / cp.ramp, 0, "includenan"), 1, "includenan");
    normal = max(0, cp.k * depth + cp.c * (u .^ 2 .* (3 - 2 * u)) .* vWorld(3, :), "includenan");   % 1xN up force; 0 for depth <= 0 (u = 0)
    force = zeros(3, 1);
    torque = zeros(3, 1);
    for i = 1:n
        if normal(i) == 0
            continue
        end
        vt = vWorld(1:2, i);
        s = vt / sqrt(vt.' * vt + cp.vs^2);   % |s| < 1: smooth regularised direction
        fWorld = [-cp.mu * normal(i) * s; -normal(i)];            % friction opposes sliding, normal pushes up (-z)
        fBody = frames.rotateWorldToBody(q, fWorld);
        force = force + fBody;
        torque = torque + cross(cp.feet(:, i), fBody);
    end
end
