function [control, status] = allocateAirmode(torque_sp, thrust_sp, M, p, airmode)
%ALLOCATEAIRMODE Normalised torque and thrust setpoints to four motor commands with a choice of MC_AIRMODE (PX4 v1.18).
%   [control, status] = alloc.allocateAirmode(torque_sp, thrust_sp, M, p, airmode)
%     torque_sp, thrust_sp, M, p, control, status   as in alloc.allocate
%     airmode   alloc.Airmode member (PX4 MC_AIRMODE)
%   Mirrors ControlAllocationSequentialDesaturation (v1.18.0), one branch per mix function there. "Desaturate along" an axis
%   means moving all motors along its column of M to bring them back into [0, 1]:
%     disabled       roll, pitch and thrust; desaturate along thrust (reducing only), roll, pitch; then yaw as below.
%                    Bit for bit alloc.allocate.
%     rollPitch      roll, pitch and thrust; desaturate along thrust, up or down; then yaw as below.
%     rollPitchYaw   all axes; desaturate along thrust, up or down, then along yaw.
%   Yaw in the first two: add yaw, desaturate along yaw with the maximum raised by 15 % of the range, then along thrust
%   (reducing only). Last, clip to [0, 1].
%   Error ids: alloc:input, alloc:params.
    checkVector(torque_sp, "torque_sp");
    checkVector(thrust_sp, "thrust_sp");
    if ~isa(M, "double") || ~isreal(M) || ~isequal(size(M), [4 6]) || ~all(isfinite(M), "all")
        error("alloc:params", "M must be a finite real 4x6 double.");
    end
    % class() and not isa(): isa of an enum class stops the grt build of the model in R2025b (#183).
    if ~strcmp(class(airmode), "alloc.Airmode") || ~isscalar(airmode)
        error("alloc:params", "airmode must be a scalar alloc.Airmode.");
    end
    cs = [torque_sp; thrust_sp];
    lo = zeros(4, 1);
    hi = ones(4, 1);

    u = M(:, 1) * cs(1) + M(:, 2) * cs(2) + M(:, 4) * cs(4) + M(:, 5) * cs(5) + M(:, 6) * cs(6);
    if airmode == alloc.Airmode.rollPitchYaw
        u = u + M(:, 3) * cs(3);
        u = desaturate(u, M(:, 6), lo, hi, false);
        u = desaturate(u, M(:, 3), lo, hi, false);
    elseif airmode == alloc.Airmode.rollPitch
        u = desaturate(u, M(:, 6), lo, hi, false);
        u = mixYaw(u, M, cs(3), lo, hi);
    else
        u = desaturate(u, M(:, 6), lo, hi, true);
        u = desaturate(u, M(:, 1), lo, hi, false);
        u = desaturate(u, M(:, 2), lo, hi, false);
        u = mixYaw(u, M, cs(3), lo, hi);
    end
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

function u = mixYaw(u, M, yaw, lo, hi)
    yawMargin = 0.15;   % MINIMUM_YAW_MARGIN: some yaw authority at full thrust
    u = u + M(:, 3) * yaw;
    u = desaturate(u, M(:, 3), lo, hi + (hi - lo) * yawMargin, false);
    u = desaturate(u, M(:, 6), lo, hi, true);
end

function u = desaturate(u, vec, lo, hi, increaseOnly)
% desaturateActuators: the full gain, then half of the gain that is left. Along the thrust column (entries -1) a positive
% gain lowers the motors, so increaseOnly means "reduce thrust only".
    gain = desaturationGain(vec, u, lo, hi);
    if increaseOnly && gain < 0
        return
    end
    u = u + gain * vec;
    gain = 0.5 * desaturationGain(vec, u, lo, hi);
    u = u + gain * vec;
end

function gain = desaturationGain(vec, u, lo, hi)
% computeDesaturationGain: k_min + k_max over the motors outside [lo, hi] whose entry in vec is at least 0.2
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
