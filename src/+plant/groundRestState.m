function x = groundRestState(params, contact)
%GROUNDRESTSTATE State of a disarmed vehicle resting level on the ground (ROADMAP M1).
%   x = plant.groundRestState(params, contact) returns the 13x1 state [pos_ned_m; vel; q_wb; rates] with
%   zero velocity, level attitude and each foot penetrating by m g / (N k), so the contact force equals the
%   weight and the net force is zero. Needs feet at equal height with their centroid under the centre of
%   mass (plant:contact otherwise): then the torque is zero as well. NED origin north and east are 0.
%   Error ids: plant:params, plant:contact.
    [m, ~, g] = validateRigidBodyParams(params);
    cp = validateContactParams(contact);
    feet = cp.feet;
    k = cp.k;
    groundZ = cp.groundZ;
    n = size(feet, 2);
    scale = max(1, max(abs(feet), [], "all"));
    if any(abs(feet(3, :) - feet(3, 1)) > 8 * eps * scale) || any(abs(mean(feet(1:2, :), 2)) > 8 * eps * scale)
        error("plant:contact", "Rest state needs feet at equal height with their centroid under the centre of mass.");
    end
    depth = m * g / (n * k);
    x = [0; 0; groundZ + depth - feet(3, 1); zeros(3, 1); 1; 0; 0; 0; zeros(3, 1)];
end
