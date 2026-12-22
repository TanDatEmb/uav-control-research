function entries = environment_params()
%ENVIRONMENT_PARAMS Air seen by the rotor group (one dictionary entry), at L0: no wind, ISA sea-level density.
%   wind_ned_m_s and air_density_kg_m3 are read by models.loopSetup (issue #56, Owner Q5). The atmosphere level and the
%   temperature offset are read by env.airDensity (#119), which the loop and the model do not call yet.
    entries.environment_params = struct( ...
        "level", struct("atmosphere", env.AtmosphereModel.isaSeaLevel), ...
        "wind_ned_m_s", zeros(3, 1), ...   % m/s NED
        "air_density_kg_m3", 1.225, ...    % kg/m^3, atmosphere L0
        "temperature_offset_k", 0);        % K, difference to the ISA temperature, atmosphere L1 only
end
