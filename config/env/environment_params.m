function entries = environment_params()
%ENVIRONMENT_PARAMS Air seen by the rotor group (one dictionary entry), at L0: no wind, ISA sea-level density.
%   models.loopSetup and trim_hover read it (issue #56, Owner Q5). The density of every plant step is
%   plant.airDensity: env.airDensity at the altitude origin_altitude_amsl_m - z of the vehicle (z NED, down positive), #119.
    entries.environment_params = struct( ...
        "level", struct("atmosphere", env.AtmosphereModel.isaSeaLevel, "wind", env.WindModel.steady), ...
        "wind_ned_m_s", zeros(3, 1), ...   % m/s NED, mean velocity of the air; its horizontal size sets the turbulence of dryden
        "air_density_kg_m3", 1.225, ...    % kg/m^3, atmosphere L0
        "temperature_offset_k", 0, ...     % K, difference to the ISA temperature, atmosphere L1 only
        "origin_altitude_amsl_m", 0);      % m, altitude of the NED origin above mean sea level, atmosphere L1 only
end
