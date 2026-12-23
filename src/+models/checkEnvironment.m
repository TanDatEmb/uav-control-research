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
            && finiteReal(environment.temperature_offset_k, [1 1]) && finiteReal(environment.origin_altitude_amsl_m, [1 1]);
    end
    if ~ok
        error(errorId, "environment must have the fields, types and sizes of environment_params, all values finite.");
    end
    environment = orderfields(environment, nominal);
    environment.level = orderfields(environment.level, nominal.level);
end

function ok = finiteReal(x, dims)
    ok = isa(x, "double") && isreal(x) && isequal(size(x), dims) && all(isfinite(x));
end
