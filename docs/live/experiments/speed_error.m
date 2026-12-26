function e = speed_error(x, ratio)
%SPEED_ERROR Speed error after a unit step, equation (14) of docs/live/math_motor.m: x = t / tau, ratio = tau / tau0.
    if ratio >= 1   % no control: the time constant of the motor itself
        e = exp(-ratio * x);
    else
        root = sqrt(1 - 4 / 5 * (1 - ratio));
        s = -(1 + [1, -1] * root) / 2;
        e = ((1 + s(2)) * exp(s(1) * x) - (1 + s(1)) * exp(s(2) * x)) / (s(2) - s(1));
    end
end
