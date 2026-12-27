function p_env = windPreset(p_env, presets, options)
%WINDPRESET Environment with a standard mean wind, turbulence level and gust (issue #336).
%   p_env = env.windPreset(p_env, presets, Name=Value)
%     p_env    environment_params (config/env); level.wind, the wind fields and gust_ned_m_s are replaced, the other gust fields only with a gust
%     presets  wind_presets (config/env)
%     Beaufort       0 to 7, mean wind; default 0 (0.1 m/s)
%     Turbulence     env.TurbulenceLevel, default none; does not depend on Beaufort
%     Heading_rad    direction to which the air moves, from north, clockwise; default 0 (a wind from the south)
%     GustLength_m   d_m of a gust along the mean wind; default 0, no gust. The size follows from the turbulence level
%                    and Height_agl_m (env.gustMagnitude), so a gust needs a level.
%     GustHold_m     distance at full size, default Inf: the gust stays
%     GustStart_s    default 0
%     Height_agl_m   height for the size of the gust, default 10
%   level.wind becomes dryden with a turbulence level, else steady. A flight at dryden needs a seed (cfg.seed).
%   Example: cfg.environment = env.windPreset(environment_params().environment_params, wind_presets().wind_presets, ...
%                Beaufort=4, Turbulence=env.TurbulenceLevel.light);
%   Error ids: env:input, and those of the argument checks of MATLAB. Setup only.
    arguments
        p_env (1, 1) struct
        presets (1, 1) struct
        options.Beaufort (1, 1) double = 0
        options.Turbulence (1, 1) env.TurbulenceLevel = env.TurbulenceLevel.none
        options.Heading_rad (1, 1) double {mustBeReal, mustBeFinite} = 0
        options.GustLength_m (1, 1) double {mustBeReal, mustBeFinite, mustBeNonnegative} = 0
        options.GustHold_m (1, 1) double {mustBeReal, mustBeNonNan, mustBeNonnegative} = Inf
        options.GustStart_s (1, 1) double {mustBeReal, mustBeFinite, mustBeNonnegative} = 0
        options.Height_agl_m (1, 1) double {mustBeReal, mustBeFinite, mustBeNonnegative} = 10
    end
    at = find(presets.beaufort.force == options.Beaufort);
    if isempty(at)
        error("env:input", "Beaufort must be one of %s.", join(string(presets.beaufort.force), ", "));
    end
    gust = options.GustLength_m > 0;
    if gust && options.Turbulence == env.TurbulenceLevel.none
        error("env:input", "The size of a gust follows from a turbulence level: give Turbulence.");
    elseif ~gust && (isfinite(options.GustHold_m) || options.GustStart_s > 0)
        error("env:input", "GustHold_m and GustStart_s need a GustLength_m.");
    end
    switch options.Turbulence
        case env.TurbulenceLevel.none, w20 = 0;
        case env.TurbulenceLevel.light, w20 = presets.turbulence.light_m_s;
        case env.TurbulenceLevel.moderate, w20 = presets.turbulence.moderate_m_s;
        case env.TurbulenceLevel.severe, w20 = presets.turbulence.severe_m_s;
    end
    windAxes = frames.quatFromBodyZYaw([0; 0; 1], options.Heading_rad);
    along = @(speed) frames.rotateBodyToWorld(windAxes, [speed; 0; 0]);

    p_env.level.wind = env.WindModel.steady;
    if options.Turbulence ~= env.TurbulenceLevel.none, p_env.level.wind = env.WindModel.dryden; end
    p_env.wind_ned_m_s = along(presets.beaufort.mean_speed_m_s(at));
    p_env.wind_speed_20ft_m_s = w20;
    p_env.gust_ned_m_s = zeros(3, 1);
    if gust
        magnitude = env.gustMagnitude(options.GustLength_m, options.Height_agl_m, w20);
        p_env.gust_ned_m_s = along(magnitude(1));
        p_env.gust_length_m = options.GustLength_m;
        p_env.gust_hold_m = options.GustHold_m;
        p_env.gust_start_s = options.GustStart_s;
    end
end
