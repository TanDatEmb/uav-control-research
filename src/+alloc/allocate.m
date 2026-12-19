function [control, status] = allocate(torque_sp, thrust_sp, M, p)
%ALLOCATE Normalised torque and thrust setpoints to four motor commands (PX4 v1.18 sequential desaturation, MC_AIRMODE 0).
%   [control, status] = alloc.allocate(torque_sp, thrust_sp, M, p)
%     torque_sp  3x1 normalised roll, pitch, yaw torque (vehicle_torque_setpoint.xyz)
%     thrust_sp  3x1 normalised thrust in FRD (vehicle_thrust_setpoint.xyz; hover is (0, 0, -MPC_THR_HOVER))
%     M          4x6 from alloc.mixMatrix (columns roll, pitch, yaw, thrust x, y, z)
%     p          CA_ROTORn_* parameters (the same struct as for alloc.effectivenessMatrix)
%   control      4x1 in [0, 1], actuator_motors.control(1:4) before the thrust model inverse
%   status       torque_setpoint_achieved, unallocated_torque (3x1), thrust_setpoint_achieved, unallocated_thrust (3x1):
%                the control_allocator_status fields, without timestamp.
%   Mirrors ControlAllocationSequentialDesaturation::mixAirmodeDisabled and ControlAllocator (v1.18.0):
%   u = M (roll, pitch, thrust x y z) without the yaw column; desaturate along the thrust column, reducing thrust only; then along roll; then along
%   pitch; then add yaw and desaturate along yaw with the actuator maximum raised by 15 % of the range, then along
%   thrust again (reducing only); finally clip to [0, 1]. desaturateActuators applies the gain k = k_min + k_max
%   (actuators with |vector entry| < 0.2 skipped), then 0.5 times the gain recomputed on the result.
%   unallocated = control_sp - scale .* (B u), norm squared below 1e-6 is "achieved".
%   M and p must come from the same profile: M is used for the allocation, while B and the scale for status are
%   recomputed from p on every call (they are not checked against M).
%   Error ids: alloc:input, alloc:params.
    checkVector(torque_sp, "torque_sp");
    checkVector(thrust_sp, "thrust_sp");
    if ~isa(M, "double") || ~isreal(M) || ~isequal(size(M), [4 6]) || ~all(isfinite(M), "all")
        error("alloc:params", "M must be a finite real 4x6 double.");
    end
    cs = [torque_sp; thrust_sp];
    lo = zeros(4, 1);
    hi = ones(4, 1);
    yawMargin = 0.15;

    u = M(:, 1) * cs(1) + M(:, 2) * cs(2) + M(:, 4) * cs(4) + M(:, 5) * cs(5) + M(:, 6) * cs(6);
    u = desaturate(u, M(:, 6), lo, hi, true);
    u = desaturate(u, M(:, 1), lo, hi, false);
    u = desaturate(u, M(:, 2), lo, hi, false);
    % mixYaw
    u = u + M(:, 3) * cs(3);
    u = desaturate(u, M(:, 3), lo, hi + (hi - lo) * yawMargin, false);
    u = desaturate(u, M(:, 6), lo, hi, true);
    control = min(max(u, lo), hi);

    B = alloc.effectivenessMatrix(p);
    [~, scale] = alloc.mixMatrix(B);
    unallocated = cs - scale .* (B * control);
    status = struct( ...
        "torque_setpoint_achieved", sum(unallocated(1:3) .^ 2) < 1e-6, ...
        "unallocated_torque", unallocated(1:3), ...
        "thrust_setpoint_achieved", sum(unallocated(4:6) .^ 2) < 1e-6, ...
        "unallocated_thrust", unallocated(4:6));
end

function u = desaturate(u, vec, lo, hi, increaseOnly)
% ControlAllocationSequentialDesaturation::desaturateActuators
    gain = desaturationGain(vec, u, lo, hi);
    if increaseOnly && gain < 0
        return
    end
    u = u + gain * vec;
    gain = 0.5 * desaturationGain(vec, u, lo, hi);
    u = u + gain * vec;
end

function gain = desaturationGain(vec, u, lo, hi)
% computeDesaturationGain: k_min + k_max over the actuators outside [lo, hi] whose vector entry is at least 0.2
    kMin = 0;
    kMax = 0;
    for i = 1:4
        if abs(vec(i)) < 0.2
            continue
        end
        if u(i) < lo(i)
            k = (lo(i) - u(i)) / vec(i);
            kMin = min(kMin, k);
            kMax = max(kMax, k);
        end
        if u(i) > hi(i)
            k = (hi(i) - u(i)) / vec(i);
            kMin = min(kMin, k);
            kMax = max(kMax, k);
        end
    end
    gain = kMin + kMax;
end

function checkVector(x, name)
    if ~isa(x, "double") || ~isreal(x) || ~isequal(size(x), [3 1]) || ~all(isfinite(x))
        error("alloc:input", "%s must be a finite real 3x1 double.", name);
    end
end
