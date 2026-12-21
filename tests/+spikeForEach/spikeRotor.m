function [y, s] = spikeRotor(u, s, pr, pp, dt)
%SPIKEROTOR Scalar rotor stand-in for the For Each spike (issue #83): first-order lag plus kF w^2 times pr.thrust_scale.
%   [y, s] = spikeForEach.spikeRotor(u, s, pr, pp, dt): u speed command [rad/s], s.w state [rad/s], pr one
%   element of p_rotor (thrust_scale, time_constant_scale), pp the whole p_propulsion (level enum, one logical
%   switch use_speed_limit), dt step [s]. y is thrust [N]. Test support only; the real rotorStep is issue #85.
    tau = 0.0125 * pr.time_constant_scale;
    s.w = s.w + dt / tau * (u - s.w);
    w = s.w;
    if pp.use_speed_limit
        w = min(w, 900);
    end
    switch pp.level
        case spikeForEach.SpikeLevel.L1
            kF = 8.54858e-6 * 0.9;
        otherwise
            kF = 8.54858e-6;
    end
    y = kF * w^2 * pr.thrust_scale;
end
