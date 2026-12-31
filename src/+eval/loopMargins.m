function [crossover_hz, phase_margin_deg, phase_crossover_hz, gain_margin_db] = loopMargins(frequency_hz, loop, evaluate)
%LOOPMARGINS Phase and gain margin of one open loop from its frequency response (issue #383).
%   [crossover_hz, phase_margin_deg, phase_crossover_hz, gain_margin_db] = eval.loopMargins(frequency_hz, loop, evaluate)
%     frequency_hz  Nx1 ascending, > 0, fine enough that gain and phase cross each limit at most once between two points
%     loop          Nx1 complex open-loop gain, sign of negative feedback (the closed loop oscillates at loop = -1)
%     evaluate      function handle: the loop at one frequency in Hz
%   Phase margin: angle of -loop where |loop| = 1, -180 to 180 deg. Several such points: the one with the smallest margin. None (also a loop that is 0 everywhere): NaN.
%   Gain margin: -20 log10 |loop| where the loop is real and negative, the change of the gain in dB that makes it oscillate; below 0 the gain
%   has to fall. Several such points: the one closest to 0 dB. None: NaN.
%   Method: sign changes between the points, then fzero on |loop| - 1 or on the phase. No toolbox.
%   Error id: eval:input.
    n = numel(frequency_hz);
    if n < 2 || ~isreal(frequency_hz) || ~isequal(size(frequency_hz), [n 1]) || ~isequal(size(loop), [n 1]) || ~all(isfinite([frequency_hz; loop])) ...
            || frequency_hz(1) <= 0 || any(diff(frequency_hz) <= 0) || ~isa(evaluate, "function_handle")
        error("eval:input", "frequency_hz and loop must be Nx1 and finite, frequency_hz ascending and above 0, evaluate a function handle.");
    end
    crossover_hz = NaN;
    phase_margin_deg = NaN;
    gain = abs(loop) - 1;
    for k = find(sign(gain(1:end - 1)) ~= sign(gain(2:end)))'
        f = root(@(f) abs(evaluate(f)) - 1, frequency_hz(k), frequency_hz(k + 1));
        margin = frames.radToDeg(angle(-evaluate(f)));
        if ~(margin >= phase_margin_deg)
            crossover_hz = f;
            phase_margin_deg = margin;
        end
    end
    phase_crossover_hz = NaN;
    gain_margin_db = NaN;
    side = sign(imag(loop));
    for k = find(side(1:end - 1) ~= side(2:end) & real(loop(1:end - 1)) < 0 & real(loop(2:end)) < 0)'
        f = root(@(f) angle(-evaluate(f)), frequency_hz(k), frequency_hz(k + 1));
        margin = -20 * log10(abs(evaluate(f)));
        if ~(abs(margin) >= abs(gain_margin_db))
            phase_crossover_hz = f;
            gain_margin_db = margin;
        end
    end
end

function f = root(fun, low, high)
    % fzero, but a point that lies on the root up to rounding, where the ends may have the same sign, is the answer itself.
    ends = [fun(low), fun(high)];
    if sign(ends(1)) == sign(ends(2))
        [~, k] = min(abs(ends));
        f = (k == 1) * low + (k == 2) * high;
    else
        f = fzero(fun, [low high]);
    end
end
