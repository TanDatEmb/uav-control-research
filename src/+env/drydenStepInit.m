function s = drydenStepInit()
%DRYDENSTEPINIT States of env.drydenStep and env.discreteGustStep at t = 0: zero, so the wind starts at the mean wind.
%   The filter states have unit variance when settled (dimensionless); the turbulence reaches its full strength after about 3 L / V.
%   gust_ticks counts the steps, gust_distance_m is the distance flown since the start of the discrete gust (#336).
    s = struct("longitudinal", 0, "lateral", zeros(2, 1), "vertical", zeros(2, 1), ...
        "gust_ticks", 0, "gust_distance_m", 0);
end
