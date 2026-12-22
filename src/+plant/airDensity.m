function air_density_kg_m3 = airDensity(x, p_env)
%AIRDENSITY Air density at the altitude of the vehicle (model block air_density, issue #119).
%   air_density_kg_m3 = plant.airDensity(x, p_env)
%     x      13x1 plant state (ADR-0001); x(3) is the NED z, down positive
%     p_env  environment_params (config/env/environment_params.m)
%   The altitude above mean sea level is p_env.origin_altitude_amsl_m - x(3); env.airDensity gives the density of the level
%   p_env.level.atmosphere there. The loop, the model and trim_hover all get their density here.
%   +plant is an allow-listed truth reader (ADR-0001 D10). Error ids: those of env.airDensity.
    air_density_kg_m3 = env.airDensity(p_env.origin_altitude_amsl_m - x(3), p_env);
end
