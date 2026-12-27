function environment = checkEnvironment(environment, nominal, errorId)
%CHECKENVIRONMENT Check cfg.environment of the run tools and of trim_hover (issue #119).
%   environment = models.checkEnvironment(environment, nominal, errorId) returns the struct with the field order of nominal
%   (config/env/environment_params.m), or raises errorId. The ranges of a level are checked by env.airDensity.
    ok = isstruct(environment) && isscalar(environment) ...
        && isequal(sort(string(fieldnames(environment))), sort(string(fieldnames(nominal))));
    if ok
        level = environment.level;
        ok = isstruct(level) && isscalar(level) && isequal(sort(fieldnames(level)), {'atmosphere'; 'wind'}) ...
            && isa(level.atmosphere, "env.AtmosphereModel") && isscalar(level.atmosphere) ...
            && isa(level.wind, "env.WindModel") && isscalar(level.wind) ...
            && finiteReal(environment.wind_ned_m_s, [3 1]) && finiteReal(environment.air_density_kg_m3, [1 1]) ...
            && finiteReal(environment.temperature_offset_k, [1 1]) && finiteReal(environment.origin_altitude_amsl_m, [1 1]) ...
            && (realDouble(environment.wind_speed_20ft_m_s) && ~(environment.wind_speed_20ft_m_s < 0 || isinf(environment.wind_speed_20ft_m_s))) ...
            && finiteReal(environment.gust_ned_m_s, [3 1]) ...
            && nonnegative(environment.gust_length_m) && environment.gust_length_m > 0 ...
            && realDouble(environment.gust_hold_m) && environment.gust_hold_m >= 0 ...
            && nonnegative(environment.gust_start_s);
    end
    if ~ok
        error(errorId, "environment must have the fields, types and sizes of environment_params, all values finite " + ...
            "(wind_speed_20ft_m_s may be NaN, gust_hold_m Inf); gust_length_m > 0, the speed at 20 ft, gust_hold_m and gust_start_s >= 0.");
    end
    environment = orderfields(environment, nominal);
    environment.level = orderfields(environment.level, nominal.level);
end

function ok = realDouble(x)
    ok = isa(x, "double") && isreal(x) && isscalar(x);
end

function ok = nonnegative(x)
    ok = finiteReal(x, [1 1]) && x >= 0;
end

function ok = finiteReal(x, dims)
    ok = isa(x, "double") && isreal(x) && isequal(size(x), dims) && all(isfinite(x));
end
