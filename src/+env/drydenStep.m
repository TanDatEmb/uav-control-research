function [wind_ned_m_s, s] = drydenStep(height_agl_m, airspeed_m_s, eta, s, p_env, dt)
%DRYDENSTEP Mean wind plus Dryden turbulence, one step (issue #63, docs/PLANT_ARCHITECTURE.md 11.1).
%   [wind_ned_m_s, s] = env.drydenStep(height_agl_m, airspeed_m_s, eta, s, p_env, dt)
%     height_agl_m  m, height above ground, up positive
%     airspeed_m_s  m/s, speed against the mean wind; at least 0.1 m/s is used
%     eta           3x1 unit normal numbers of this step for u, v, w (env.windWhiteNoise)
%     s             filter states (env.drydenStepInit); the output uses the states before the update
%     p_env         wind_ned_m_s, 3x1 m/s: velocity of the air, NED (not the direction it comes from);
%                   wind_speed_20ft_m_s, W_20 in m/s, or NaN for the horizontal speed of the mean wind
%                   (realmax means the same: the tunable p of the model holds no NaN, see models.tunable)
%     dt            s, step
%     wind_ned_m_s  3x1 m/s NED, mean wind + [u_g; v_g; w_g] turned from the wind axes
%   Spectra: MIL-F-8785C with the scales of env.drydenParameters, strength set by W_20 (0: no
%   turbulence). Frozen field: the vehicle flies through a fixed gust pattern, weak at hover, where V = |W|.
%   Filters, delta_u = V dt / L_u, delta_v = V dt / L_v, delta_w = V dt / L_w, each axis with its own delta and phi = exp(-delta).
%   Unit variance before sigma (u: for every delta; v, w: for delta much smaller than 1):
%     u     s+ = phi s + sqrt(1 - phi^2) eta,  u_g = sigma_u s
%     v, w  double pole and zero:  n = eta / sqrt(delta),  s1+ = phi s1 + (1 - phi) n,
%           s2+ = phi s2 + delta phi s1 + (1 - phi - delta phi) n,  v_g = sigma_v (sqrt(3) s1 + (1 - sqrt(3)) s2)
%   Wind axes: u_g along the horizontal mean wind, w_g down, v_g completes the right-handed set.
%   The caller checks the inputs (plant.windStep). Code generation compatible.
    minimumAirspeed = 0.1;   % m/s, keeps the time L / V finite
    meanWind = p_env.wind_ned_m_s;
    w20 = p_env.wind_speed_20ft_m_s;
    if isnan(w20) || w20 == realmax
        w20 = sqrt(meanWind(1)^2 + meanWind(2)^2);
    end
    [lengthScale, sigma] = env.drydenParameters(height_agl_m, w20);
    ratio = dt * max(airspeed_m_s, minimumAirspeed) ./ lengthScale;   % delta_u, delta_v, delta_w

    gust = [sigma(1) * s.longitudinal; sigma(2) * secondOrderOutput(s.lateral); sigma(3) * secondOrderOutput(s.vertical)];
    windAxes = frames.quatFromBodyZYaw([0; 0; 1], atan2(meanWind(2), meanWind(1)));
    wind_ned_m_s = meanWind + frames.rotateBodyToWorld(windAxes, gust);

    s.longitudinal = exp(-ratio(1)) * s.longitudinal + sqrt(-expm1(-2 * ratio(1))) * eta(1);
    s.lateral = secondOrderUpdate(s.lateral, eta(2), ratio(2));
    s.vertical = secondOrderUpdate(s.vertical, eta(3), ratio(3));
end

function y = secondOrderOutput(x)
    y = sqrt(3) * x(1) + (1 - sqrt(3)) * x(2);
end

function next = secondOrderUpdate(x, eta, ratio)
    phi = exp(-ratio);
    gain = -expm1(-ratio);   % 1 - phi
    n = eta / sqrt(ratio);
    next = [phi * x(1) + gain * n; phi * x(2) + ratio * phi * x(1) + (gain - ratio * phi) * n];
end
