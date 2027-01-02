function e = mission_wind_environment(w, base)
%MISSION_WIND_ENVIRONMENT The environment of the wind on the Mission page (issue #416).
%   e = mission_wind_environment(w, base): w is plan.wind of tools/mission_plan.m, base environment_params (config/env) or the environment
%   of a mission, whose other fields stay. Empty if env.windPreset does not take the combination (a gust without turbulence).
    e = [];
    if w.gust && w.turbulence == "none", return, end
    options = {};
    if w.gust
        hold = w.gust_hold_m;
        if hold < 0, hold = Inf; end
        options = {"GustLength_m", w.gust_length_m, "GustHold_m", hold, "GustStart_s", w.gust_start_s};
    end
    e = env.windPreset(base, wind_presets().wind_presets, "Beaufort", w.beaufort, "Turbulence", env.TurbulenceLevel.(w.turbulence), ...
        "Heading_rad", frames.degToRad(w.towards_deg), options{:});
end
