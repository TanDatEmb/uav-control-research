function g = attitudeParams(p)
%ATTITUDEPARAMS Validated attitude controller gains from the PX4 parameter struct (names verbatim, D27), converted as
%   MulticopterAttitudeControl::parameters_updated does (PX4 v1.18.0): proportional gain with the yaw gain divided by the yaw
%   weight, weight clamped to [0, 1], rate limits and feed-forward limit in rad/s (degrees converted once, frames.degToRad),
%   reference model frequency at least 0.1 rad/s, feed-forward gain clamped to [0, 1].
%   Fields: gain (3x1), yaw_w, rate_limit (3x1), omega_n, ff_gain, ff_max. Error id: ctrl:params.
    if ~isstruct(p) || ~isscalar(p)
        error("ctrl:params", "p must be a scalar struct.");
    end
    gain = [num(p, "MC_ROLL_P"); num(p, "MC_PITCH_P"); num(p, "MC_YAW_P")];
    yawW = min(max(num(p, "MC_YAW_WEIGHT"), 0), 1);
    if yawW > 1e-4
        gain(3) = gain(3) / yawW;
    end
    limitDeg = [num(p, "MC_ROLLRATE_MAX"); num(p, "MC_PITCHRATE_MAX"); num(p, "MC_YAWRATE_MAX")];
    ffMaxDeg = num(p, "MC_REF_FF_MAX");
    if any(limitDeg < 0) || ffMaxDeg < 0
        error("ctrl:params", "Rate limits and MC_REF_FF_MAX must be >= 0.");
    end
    g.gain = gain;
    g.yaw_w = yawW;
    g.rate_limit = frames.degToRad(limitDeg);
    g.omega_n = max(num(p, "MC_REF_W_N"), 0.1);
    g.ff_gain = min(max(num(p, "MC_REF_FF"), 0), 1);
    g.ff_max = max(frames.degToRad(ffMaxDeg), 0);
end

function x = num(p, name)
    if ~isfield(p, name)
        error("ctrl:params", "p lacks %s.", name);
    end
    x = p.(name);
    if ~isa(x, "double") || ~isscalar(x) || ~isreal(x) || ~isfinite(x)
        error("ctrl:params", "%s must be a finite real double scalar.", name);
    end
end
