function [factor, effectiveness] = yawGainForTilt(p)
%YAWGAINFORTILT Factor for MC_YAWRATE_K that keeps the yaw loop gain of upright motors (issue #359).
%   [factor, effectiveness] = alloc.yawGainForTilt(p), p as for alloc.effectivenessMatrix
%   effectiveness is the yaw torque per normalised yaw command, divided by the one of the same rotors with upright axes:
%   the yaw scale of alloc.mixMatrix at 0 deg over the one of p. factor = 1 / effectiveness; the suggested gain is
%   factor * MC_YAWRATE_K. It covers P, I and D. MC_YAWRATE_FF and the integral limit MC_YR_INT_LIM are not scaled by K:
%   in torque they grow with the effectiveness. Nothing is changed here, the caller shows the value. Upright axes give 1.
%   Error id: alloc:params.
    [~, scale] = alloc.mixMatrix(alloc.effectivenessMatrix(p));
    [~, upright] = alloc.mixMatrix(alloc.effectivenessMatrix(alloc.withRotorAxes(p, repmat([0; 0; -1], 1, 4))));
    effectiveness = upright(3) / scale(3);
    factor = 1 / effectiveness;
end
