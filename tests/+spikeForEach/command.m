function u = command(k, dt)
%COMMAND Deterministic 16x1 rotor speed command of the For Each spike at step k (issue #83). Test support only.
%   Different frequency per slot, 175 to 975 rad/s, so every rotor moves differently and its state differs.
    t = k * dt;
    u = 575 + 400 * sin(2 * pi * (0.5 + 0.25 * (1:16)') * t);
end
