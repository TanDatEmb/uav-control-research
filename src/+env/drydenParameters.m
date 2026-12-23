function [length_scale_m, intensity_m_s] = drydenParameters(height_agl_m, wind_speed_20ft_m_s)
%DRYDENPARAMETERS Turbulence length scales and intensities of MIL-F-8785C, low-altitude model (issue #63).
%   [length_scale_m, intensity_m_s] = env.drydenParameters(height_agl_m, wind_speed_20ft_m_s)
%     height_agl_m         m, height above ground, up positive; limited to 3.048 .. 304.8 m (10 to 1000 ft)
%     wind_speed_20ft_m_s  m/s, >= 0, horizontal wind speed at 20 ft (W_20)
%     length_scale_m       3x1 m, [L_u; L_v; L_w]
%     intensity_m_s        3x1 m/s, [sigma_u; sigma_v; sigma_w], standard deviations
%   c = 0.177 + 0.000823 h (h in ft),  L_w = h,  L_u = L_v = h / c^1.2,  sigma_w = 0.1 W_20,  sigma_u = sigma_v = sigma_w / c^0.4.
%   The caller checks the inputs (plant.windStep).
    h = min(max(height_agl_m, 3.048), 304.8);
    c = 0.177 + (0.000823 / 0.3048) * h;   % the standard gives the slope per ft
    horizontal = h / c^1.2;
    length_scale_m = [horizontal; horizontal; h];
    sigmaW = 0.1 * wind_speed_20ft_m_s;
    sigmaU = sigmaW / c^0.4;
    intensity_m_s = [sigmaU; sigmaU; sigmaW];
end
