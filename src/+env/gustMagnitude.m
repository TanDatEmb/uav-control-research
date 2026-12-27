function magnitude_m_s = gustMagnitude(gust_length_m, height_agl_m, wind_speed_20ft_m_s)
%GUSTMAGNITUDE Size of a discrete gust that fits the turbulence, MIL-F-8785C 3.7.3.5 (issue #336).
%   magnitude_m_s = env.gustMagnitude(gust_length_m, height_agl_m, wind_speed_20ft_m_s)
%     gust_length_m        m, > 0, d_m of the gust
%     height_agl_m         m, >= 0, height above ground, up positive; limited as in env.drydenParameters
%     wind_speed_20ft_m_s  m/s, >= 0, W_20
%     magnitude_m_s        3x1 m/s, V_m of a gust along the mean wind, across it and vertical
%   Figure 8 of the standard is one curve for the three axes, without a formula. Its formula (F. B. Leahy, NASA MSFC,
%   NTRS 20080014847): V_m = 2.576 sigma sqrt(1 - exp(-2 d_m / L)), the value that 1 % of the gusts exceed in size when the
%   wind had no gust the distance d_m before. sigma and L come from env.drydenParameters. Setup only. Error id: env:input.
    for value = {gust_length_m, height_agl_m, wind_speed_20ft_m_s}
        if ~isa(value{1}, "double") || ~isreal(value{1}) || ~isscalar(value{1}) || ~isfinite(value{1})
            error("env:input", "The inputs must be finite real double scalars.");
        end
    end
    if ~(gust_length_m > 0) || ~(height_agl_m >= 0) || ~(wind_speed_20ft_m_s >= 0)
        error("env:input", "gust_length_m must be > 0, height_agl_m (up positive) and wind_speed_20ft_m_s >= 0.");
    end
    [lengthScale, sigma] = env.drydenParameters(height_agl_m, wind_speed_20ft_m_s);
    onePercent = sqrt(2) * erfinv(0.99);   % 2.576, two-sided
    magnitude_m_s = onePercent * sigma .* sqrt(-expm1(-2 * gust_length_m ./ lengthScale));
end
