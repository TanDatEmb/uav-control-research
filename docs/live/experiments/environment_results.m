function r = environment_results(p)
%ENVIRONMENT_RESULTS Quantities of docs/live/math_environment.m from its equations, p from environment_data. Never calls the model.
%   Fields: density (function of the height, equation (3)), wind20 (W_20, m/s), sigma (3x1 m/s), length (3x1 m) (5), fall (11, m/s)
%   and the constants of the form.
    r.constants = struct("T0", 288.15, "p0", 101325, "lapse", 0.0065, "Ra", 287.05287, "g", 9.80665, ...
        "c0", 0.177, "c1", 0.000823 / 0.3048);   % K, Pa, K/m, J/(kg K), m/s^2 (standard atmosphere), 1, 1/m (gusts)
    k = r.constants;
    Ts = k.T0 + p.environment.temperature_offset_k;
    r.density = @(h) k.p0 / (k.Ra * Ts) * (1 - k.lapse * h / Ts).^(k.g / (k.Ra * k.lapse) - 1);
    h = p.gust_height_m;
    c = k.c0 + k.c1 * h;
    r.wind20 = p.environment.wind_speed_20ft_m_s;
    if isnan(r.wind20), r.wind20 = norm(p.environment.wind_ned_m_s(1:2)); end
    vertical = r.wind20 / 10;
    r.sigma = [vertical / c^(2/5); vertical / c^(2/5); vertical];
    r.length = [h / c^(6/5); h / c^(6/5); h];
    r.fall = sqrt(2 * p.mass_properties.mass_kg * p.vehicle.gravity_m_s2 / (r.density(0) * p.body_aero_params.drag_area_m2(3)));
end
