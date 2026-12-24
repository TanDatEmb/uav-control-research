function air_density_kg_m3 = airDensity(altitude_amsl_m, p_env)
%AIRDENSITY Air density at an altitude (atmosphere levels L0 and L1, issue #119, ADR-0005 D31).
%   air_density_kg_m3 = env.airDensity(altitude_amsl_m, p_env)
%     altitude_amsl_m  m, altitude above mean sea level, up positive (not NED z); not read at L0
%     p_env            environment_params (config/env/environment_params.m), non-tunable: level.atmosphere,
%                      air_density_kg_m3 (L0 only), temperature_offset_k (K, L1 only)
%   Levels:
%     isaSeaLevel  the constant p_env.air_density_kg_m3
%     isaAltitude  troposphere of ISO 2533:1975 with the whole temperature profile shifted by the offset dT:
%                  T = T0 + dT - L h,  p = p0 (T / (T0 + dT))^(g0 / (R L)),  rho = p / (R T)
%   The pressure is hydrostatic for the shifted profile (p0 at sea level), because altitude_amsl_m is a true altitude, as
%   in the simulation. The "ISA+20" of performance charts takes the pressure altitude instead (pressure of the unshifted
%   ISA) and gives a density 0.8 % lower at 1000 m and +20 K; the two agree at sea level or without an offset.
%   ISA uses geopotential altitude; the geometric altitude is used as is, which lowers the density by less than 0.002 %
%   at 1 km and 0.25 % at 11 km.
%   L1 range: -2000 m to 11000 m, offset -60 K to 60 K. Error ids: env:input, env:params.
%   Home:
%     order | 100
%     eq | T = T_0 + \Delta T - L\,h
%     eq | p = p_0\left(\frac{T}{T_0 + \Delta T}\right)^{g_0/(R\,L)}
%     eq | \rho = \frac{p}{R\,T}
%     text | Troposphere of ISO 2533:1975 with the whole temperature profile shifted by the offset. $T_0$, $p_0$, $L$, $g_0$ and $R$ are the defining constants of the standard and sit in env.airDensity, not in config/.
%     sym | h | altitude above mean sea level | m | p.environment.origin_altitude_amsl_m
%     sym | \Delta T | temperature offset | K | p.environment.temperature_offset_k
%     sym | \rho_0 | sea-level density used by the level isaSeaLevel | kg/m^3 | p.environment.air_density_kg_m3
%     try | rho = env.airDensity(p.environment.origin_altitude_amsl_m, p.environment)
%   Doc: docs/project_home.m#env_airDensity
    % class() and not isa(): isa of an enum class stops the grt build of the model in R2025b (#183).
    if ~strcmp(class(p_env.level.atmosphere), "env.AtmosphereModel") || ~isscalar(p_env.level.atmosphere)
        error("env:params", "p_env.level.atmosphere must be an env.AtmosphereModel member.");
    end
    if p_env.level.atmosphere == env.AtmosphereModel.isaSeaLevel   % if, not switch: 3x faster on an enum, called at 4 kHz
        if ~isa(p_env.air_density_kg_m3, "double") || ~isreal(p_env.air_density_kg_m3) ...
                || ~isscalar(p_env.air_density_kg_m3) || ~isfinite(p_env.air_density_kg_m3) ...
                || ~(p_env.air_density_kg_m3 > 0)
            error("env:params", "air_density_kg_m3 must be a finite real double scalar > 0.");
        end
        air_density_kg_m3 = p_env.air_density_kg_m3;
    elseif p_env.level.atmosphere == env.AtmosphereModel.isaAltitude
        air_density_kg_m3 = isaDensity(altitude_amsl_m, p_env.temperature_offset_k);
    else
        error("env:params", "This atmosphere level is not implemented.");
    end
end

function rho = isaDensity(h, dT)
    if ~isa(h, "double") || ~isreal(h) || ~isscalar(h) || ~(h >= -2000 && h <= 11000)
        error("env:input", "altitude_amsl_m must be a real double scalar from -2000 m to 11000 m.");
    end
    if ~isa(dT, "double") || ~isreal(dT) || ~isscalar(dT) || ~(abs(dT) <= 60)
        error("env:params", "temperature_offset_k must be a real double scalar from -60 K to 60 K.");
    end
    % Defining constants of ISO 2533:1975. g0 belongs to the standard and is not the gravity of the vehicle model.
    T0 = 288.15;       % K
    p0 = 101325;       % Pa
    L = 0.0065;        % K/m
    g0 = 9.80665;      % m/s^2
    R = 287.05287;     % J/(kg K)
    seaLevelT = T0 + dT;
    T = seaLevelT - L * h;
    p = p0 * (T / seaLevelT)^(g0 / (R * L));
    rho = p / (R * T);
end
