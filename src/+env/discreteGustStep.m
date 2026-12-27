function [gust_ned_m_s, s] = discreteGustStep(airspeed_m_s, s, p_env, dt)
%DISCRETEGUSTSTEP Discrete "1 - cosine" gust of MIL-F-8785C 3.7.1.3, one step (issue #336).
%   [gust_ned_m_s, s] = env.discreteGustStep(airspeed_m_s, s, p_env, dt)
%     airspeed_m_s  m/s, speed against the mean wind; at least 0.1 m/s is used, as in env.drydenStep
%     s             gust_ticks and gust_distance_m of env.drydenStepInit; the output uses the states before the update
%     p_env         gust_ned_m_s (V_m), gust_length_m (d_m), gust_hold_m, gust_start_s of environment_params
%     dt            s, step
%   With x, the distance flown through the air since gust_start_s, the gust is V_m times
%     (1 - cos(pi x / d_m)) / 2 up to d_m, then 1 for gust_hold_m, then the same shape down to 0.
%   gust_hold_m = Inf is the single gust of the standard, a finite value two of them, the second with the opposite sign.
%   Frozen field, as the turbulence: hovering in calm air the vehicle takes d_m / 0.1 s to enter the gust.
%   The caller checks the inputs (plant.windStep). Code generation compatible.
    minimumAirspeed = 0.1;   % m/s
    x = s.gust_distance_m;
    y = x - p_env.gust_length_m - p_env.gust_hold_m;   % distance into the way down; -Inf without one
    gust_ned_m_s = p_env.gust_ned_m_s * (rise(x / p_env.gust_length_m) - rise(y / p_env.gust_length_m));
    if s.gust_ticks >= round(p_env.gust_start_s / dt)
        s.gust_distance_m = x + max(airspeed_m_s, minimumAirspeed) * dt;
    end
    s.gust_ticks = s.gust_ticks + 1;
end

function y = rise(ratio)
    y = (1 - cos(pi * min(max(ratio, 0), 1))) / 2;
end
