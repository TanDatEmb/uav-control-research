function ratio = climb_thrust(w, q)
%CLIMB_THRUST Thrust in a climb over the thrust in hover, equation (10) of docs/live/math_propeller.m: w = V_c / v_h.
    u = (w - q) / 2 + sqrt((w - q).^2 / 4 + 1 + q);
    ratio = 1 - q * (u - 1);
end
