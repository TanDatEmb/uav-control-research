function s = drydenStepInit()
%DRYDENSTEPINIT Filter states of env.drydenStep at t = 0: zero, so the wind starts at the mean wind.
%   The states have unit variance when settled (dimensionless); the turbulence reaches its full strength after about 3 L / V.
    s = struct("longitudinal", 0, "lateral", zeros(2, 1), "vertical", zeros(2, 1));
end
