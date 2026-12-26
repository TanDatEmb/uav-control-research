function entries = environment_params()
%ENVIRONMENT_PARAMS Air seen by the rotor group (one dictionary entry), at L0: no wind, ISA sea-level density.
%   models.loopSetup and trim_hover read it (issue #56, Owner Q5). The density of every plant step is
%   plant.airDensity: env.airDensity at the altitude origin_altitude_amsl_m - z of the vehicle (z NED, down positive), #119.
%   The W_20 and gust fields act at wind level dryden only (#336). env.windPreset fills them from standard levels.
    entries.environment_params = struct( ...
        "level", struct("atmosphere", env.AtmosphereModel.isaSeaLevel, "wind", env.WindModel.steady), ...
        "wind_ned_m_s", zeros(3, 1), ...   % m/s NED, mean velocity of the air
        "wind_speed_20ft_m_s", NaN, ...    % m/s, W_20, sets the strength of the turbulence; NaN: horizontal size of wind_ned_m_s
        "gust_ned_m_s", zeros(3, 1), ...   % m/s NED, full size of the discrete gust, added to the wind; 0: no gust
        "gust_length_m", 3, ...            % m, distance in the air over which the gust grows to its full size (d_m)
        "gust_hold_m", Inf, ...            % m, distance at full size before it falls again over gust_length_m; Inf: it stays
        "gust_start_s", 0, ...             % s, time from the start of the simulation to the start of the gust
        "air_density_kg_m3", 1.225, ...    % kg/m^3, atmosphere L0
        "temperature_offset_k", 0, ...     % K, difference to the ISA temperature, atmosphere L1 only
        "origin_altitude_amsl_m", 0);      % m, altitude of the NED origin above mean sea level, atmosphere L1 only
end
