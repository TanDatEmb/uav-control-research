function factor = groundEffectFactor(height_agl_m, down_axis_frd, position_frd_m, radius_m)
%GROUNDEFFECTFACTOR Thrust ratio T_IGE / T_OGE of one rotor near the ground (issue #154, ADR-0005 D38).
%   factor = propulsion.groundEffectFactor(height_agl_m, down_axis_frd, position_frd_m, radius_m)
%     height_agl_m    m, height of the body origin above the ground (RotorEnvironment)
%     down_axis_frd   3x1 unit vector, NED down in body FRD (RotorEnvironment)
%     position_frd_m  3x1 m, hub position from the body origin (p_rotor(i))
%     radius_m        m, > 0, rotor radius
%   Cheeseman and Bennett (1955), as in Leishman, Principles of Helicopter Aerodynamics, ch. 5:
%     z_h = height_agl_m - position . down,  factor = 1 / (1 - (R / (4 z_h))^2)
%   z_h / R is held at 0.5 (factor 4/3): the formula is not meant for lower heights and is singular at 0.25.
%   Fade: the formula reaches 1 only at infinity. From z_h = 4 R (gain 0.4 %) to 8 R the gain is blended smoothly to 0,
%   so the factor is exactly 1 above 8 R and flight away from the ground does not change.
%   Multiplies the thrust only, at a given rotor speed; meant for a rotor whose thrust axis is close to vertical.
%   Code generation compatible. The caller checks the inputs, as for propulsion.rotorStep. Not wired in yet.
    heldRatio = 0.5;        % z_h / R, lowest height used in the formula
    fadeStartRatio = 4;     % z_h / R, full formula up to here
    fadeEndRatio = 8;       % z_h / R, no ground effect from here

    hubHeight = height_agl_m - position_frd_m' * down_axis_frd;
    ratio = max(hubHeight / radius_m, heldRatio);
    gain = 1 / ((4 * ratio)^2 - 1);   % 1 / (1 - (R / (4 z_h))^2) - 1
    u = min(max((ratio - fadeStartRatio) / (fadeEndRatio - fadeStartRatio), 0), 1);
    factor = 1 + (1 - u^2 * (3 - 2 * u)) * gain;
end
