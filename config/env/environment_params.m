function entries = environment_params()
%ENVIRONMENT_PARAMS Air seen by the rotor group at L0 (one dictionary entry): no wind, ISA sea-level density.
%   Constants until the environment module (#63) replaces them; read by models.loopSetup (issue #56, Owner Q5).
    entries.environment_params = struct( ...
        "wind_ned_m_s", zeros(3, 1), ...   % m/s NED
        "air_density_kg_m3", 1.225);       % kg/m^3
end
