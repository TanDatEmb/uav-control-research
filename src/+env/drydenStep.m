function [wind_ned_m_s, s] = drydenStep(height_agl_m, airspeed_m_s, eta, s, p_env, dt)
%DRYDENSTEP Mean wind plus Dryden turbulence, one step (issue #63, docs/PLANT_ARCHITECTURE.md 11.1).
%   [wind_ned_m_s, s] = env.drydenStep(height_agl_m, airspeed_m_s, eta, s, p_env, dt)
%     height_agl_m  m, height above ground, up positive
%     airspeed_m_s  m/s, speed against the mean wind; at least 0.1 m/s is used
%     eta           3x1 unit normal numbers of this step for u, v, w (env.windWhiteNoise)
%     s             filter states (env.drydenStepInit); the output uses the states before the update
%     p_env         wind_ned_m_s, 3x1 m/s: velocity of the air, NED (not the direction it comes from);
%                   wind_speed_20ft_m_s, W_20 in m/s, or NaN for the horizontal speed of the mean wind
%     dt            s, step
%     wind_ned_m_s  3x1 m/s NED, mean wind + [u_g; v_g; w_g] turned from the wind axes
%   Spectra: MIL-F-8785C with the scales of env.drydenParameters, strength set by W_20 (0: no
%   turbulence). Frozen field: the vehicle flies through a fixed gust pattern, weak at hover, where V = |W|.
%   Filters with T = L / V, phi = exp(-dt / T), a unit variance before sigma:
%     u     x+ = phi x + sqrt(1 - phi^2) eta,  u_g = sigma_u x
%     v, w  double pole and zero:  n = eta sqrt(T / dt),  x1+ = phi x1 + (1 - phi) n,
%           x2+ = phi x2 + (dt / T) phi x1 + (1 - phi - (dt / T) phi) n,  v_g = sigma_v (sqrt(3) x1 + (1 - sqrt(3)) x2)
%   Wind axes: u_g along the horizontal mean wind, w_g down, v_g completes the right-handed set.
%   The caller checks the inputs (plant.windStep). Code generation compatible.
    minimumAirspeed = 0.1;   % m/s, keeps T finite
    meanWind = p_env.wind_ned_m_s;
    w20 = p_env.wind_speed_20ft_m_s;
    if isnan(w20)
        w20 = sqrt(meanWind(1)^2 + meanWind(2)^2);
    end
    [lengthScale, sigma] = env.drydenParameters(height_agl_m, w20);
    ratio = dt * max(airspeed_m_s, minimumAirspeed) ./ lengthScale;   % dt / T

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
