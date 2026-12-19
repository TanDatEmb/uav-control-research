function g = rateParams(p)
%RATEPARAMS Validated gain vectors of the rate controller from the PX4 parameter struct (names verbatim, D27).
%   g.P, g.I, g.D, g.FF, g.lim (3x1, roll pitch yaw; P, I, D already multiplied by K as in
%   MulticopterRateControl::parameters_updated) and g.yaw_cutoff_hz. Error id: ctrl:params.
    if ~isstruct(p) || ~isscalar(p)
        error("ctrl:params", "p must be a scalar struct.");
    end
    k = [num(p, "MC_ROLLRATE_K"); num(p, "MC_PITCHRATE_K"); num(p, "MC_YAWRATE_K")];
    g.P = k .* [num(p, "MC_ROLLRATE_P"); num(p, "MC_PITCHRATE_P"); num(p, "MC_YAWRATE_P")];
    g.I = k .* [num(p, "MC_ROLLRATE_I"); num(p, "MC_PITCHRATE_I"); num(p, "MC_YAWRATE_I")];
    g.D = k .* [num(p, "MC_ROLLRATE_D"); num(p, "MC_PITCHRATE_D"); num(p, "MC_YAWRATE_D")];
    g.FF = [num(p, "MC_ROLLRATE_FF"); num(p, "MC_PITCHRATE_FF"); num(p, "MC_YAWRATE_FF")];
    g.lim = [num(p, "MC_RR_INT_LIM"); num(p, "MC_PR_INT_LIM"); num(p, "MC_YR_INT_LIM")];
    g.yaw_cutoff_hz = num(p, "MC_YAW_TQ_CUTOFF");
    if any(g.lim < 0) || g.yaw_cutoff_hz < 0
        error("ctrl:params", "Integrator limits and MC_YAW_TQ_CUTOFF must be >= 0.");
    end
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
