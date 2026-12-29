function r = averageStepResponse(time_s, command, response, usable, told, look_back_s, least)
%AVERAGESTEPRESPONSE Average response to a unit step of the command, estimated from a whole flight (issue #370).
%   r = eval.averageStepResponse(time_s, command, response, usable, told, look_back_s, least) takes Nx1 columns on an even time
%   grid (s): the setpoint and the measurement of one loop (same unit), usable (logical, false where the loop does not run
%   or the setpoint is not finite) and told (logical, true at a sample where the mission changed any of its commands). look_back_s is the
%   length of the response, least the smallest RMS of the command about its mean, in a block, that counts as a command (its unit).
%   Method: the response is a sum of unit step responses, one for every change of the command, plus an offset per block. The
%   unit step response is a line through 30 knots, dense at the start and zero at lag 0, found by least squares with a small
%   penalty on its curvature. The flight is cut in blocks of three look-backs. Every block has the same weight, else one large
%   step decides alone. Samples count only when the whole look-back before them is usable, blocks only when the mission
%   changed a command in or shortly before them.
%   The method assumes a linear loop. Limits make the response depend on the size of the command: when the sizes of the
%   blocks are at least 3 times apart, small and large commands are estimated apart and r has two elements. Fields:
%     size            "all", "small" or "large"
%     reason          "" for a curve that can be trusted, else why there is none; then every value below but blocks is NaN
%     lag_s, response   the curve (columns), the command is 1
%     spread          two standard errors of the average, from leaving out one block at a time (NaN with one block)
%     rise_s          from 0.1 to 0.9 of the command; NaN if 0.9 is not reached
%     overshoot_pct   peak above the command, percent, at least 0
%     settle_s        time after which the curve stays within 5 % of the command; Inf if that is not within the look-back
%     end_value       mean of the last 5 % of the curve
%     blocks          number of blocks with a command
%     command_rms     median RMS of the command about its mean, over the blocks
%     fit             share of the measurement that the curve of the other blocks explains (one block: of its own curve)
%   The limits of reason decide what is shown. They are not pass limits of a flight.
%   Error id: eval:input.
    n = numel(time_s);
    if ~isnumeric(time_s) || ~iscolumn(time_s) || n < 3 || ~all(isfinite(time_s)) || ~all(diff(time_s) > 0) ...
            || max(diff(time_s)) - min(diff(time_s)) > 1e-6
        error("eval:input", "time_s must be Nx1, finite and evenly spaced.");
    end
    if ~isequal(size(command), [n 1]) || ~isequal(size(response), [n 1]) || ~isequal(size(usable), [n 1]) || ~isequal(size(told), [n 1]) ...
            || ~islogical(usable) || ~islogical(told) || ~all(isfinite([command(usable); response(usable)]))
        error("eval:input", "command, response, usable and told must be Nx1, finite where usable.");
    end
    if ~isscalar(look_back_s) || ~(look_back_s > 0) || ~isscalar(least) || ~(least > 0)
        error("eval:input", "look_back_s and least must be positive.");
    end
    Knots = 30;
    step = (time_s(end) - time_s(1)) / (n - 1);
    group = max(1, round(look_back_s / 200 / step));   % samples per bin
    bins = floor(n / group);
    lags = round(look_back_s / (group * step));        % bins per look-back
    lag = (0:lags)' * group * step;
    if lags < Knots || bins < 2 * lags
        r = refused("all", "flight too short", 0, lag); return
    end
    command(~usable) = 0; response(~usable) = 0;
    u = bin(command); y = bin(response); good = bin(double(usable)) == 1;
    row = filter(ones(lags + 2, 1), 1, double(~good)) < 0.5 & (1:bins)' > lags + 1;
    commanded = filter(ones(lags + 1, 1), 1, double(bin(double(told)) > 0)) > 0.5;

    knots = lag(end) * ((0:Knots)' / Knots) .^ 1.5;
    shape = interp1(knots, eye(Knots + 1), lag); shape(:, 1) = [];   % zero at lag 0
    bend = diff(eye(Knots + 1), 2); bend(:, 1) = [];
    x = zeros(bins, Knots); change = [0; diff(u)];
    for k = 1:Knots, x(:, k) = filter(shape(:, k), 1, change); end
    x(lags + 2:end, end) = x(lags + 2:end, end) + u(1:bins - lags - 1);   % older changes: the last value of the curve

    block = struct("G", {}, "g", {}, "yy", {}, "amp", {}); quiet = 0;
    for first = 1:3 * lags:bins
        in = (first:min(first + 3 * lags - 1, bins))'; in = in(row(in));
        rest = in(~commanded(in));
        if numel(rest) >= lags / 4, quiet = max(quiet, std(u(rest), 1)); end
        if numel(in) < lags / 2 || ~any(commanded(in)), continue, end
        a = x(in, :) - mean(x(in, :), 1); b = y(in) - mean(y(in));
        block(end + 1) = struct("G", a' * a, "g", a' * b, "yy", b' * b, "amp", std(u(in), 1)); %#ok<AGROW>
    end
    if isempty(block), r = refused("all", "no command on this axis", 0, lag); return, end
    amp = [block.amp];
    has = amp >= max(least, 0.02 * max(amp));
    if ~any(has), r = refused("all", "command too small", 0, lag); return, end
    block = block(has); amp = amp(has);
    if max(amp) >= 3 * min(amp)
        middle = sqrt(max(amp) * min(amp));
        r = [solve(block(amp <= middle), "small"), solve(block(amp > middle), "large")];
    else
        r = solve(block, "all");
    end

    function v = bin(v)
        v = mean(reshape(v(1:group * bins), group, bins), 1)';
    end

    function q = solve(b, name)
        m = numel(b); size_ = [b.amp]; G = zeros(Knots); g = zeros(Knots, 1); yy = 0;
        for i = 1:m   % the same weight for every block
            w = 1 / trace(b(i).G);
            b(i).G = w * b(i).G; b(i).g = w * b(i).g; b(i).yy = w * b(i).yy;
            G = G + b(i).G; g = g + b(i).g; yy = yy + b(i).yy;
        end
        penalty = trace(G) / Knots * (1e-2 * (bend' * bend) + 1e-9 * eye(Knots));
        c = (G + penalty) \ g; curve = [0; shape(2:end, :) * c];
        spread = nan(lags + 1, 1); fit = 1 - (yy - 2 * c' * g + c' * G * c) / yy;
        if m > 1
            other = zeros(lags + 1, m); left = 0;
            for i = 1:m
                d = (G - b(i).G + penalty) \ (g - b(i).g); other(:, i) = shape * d;
                left = left + b(i).yy - 2 * d' * b(i).g + d' * b(i).G * d;
            end
            spread = 2 * sqrt((m - 1) / m * sum((other - mean(other, 2)) .^ 2, 2)); fit = 1 - left / yy;
        end
        % Would these commands show a known response? Three first orders and one that oscillates.
        s = knots(2:end) / lag(end);
        known = [1 - exp(-s ./ [0.03 0.1 0.25]), 1 - exp(-s / 0.1) .* cos(2 * pi * s / 0.4)];
        missed = max(abs(shape * ((G + penalty) \ (G * known) - known)), [], "all");
        ratio = median(size_) / quiet;   % command over what the setpoint does while the mission holds
        reason = "";
        if missed > 0.05, reason = "command does not show the whole response";
        elseif ratio < 2 || (m == 1 && ratio < 10), reason = "setpoint moves without a command";
        elseif ~(fit >= 0.7) || (m == 1 && ~(fit >= 0.9)), reason = "command does not explain the motion";
        elseif m > 1 && max(spread) > 0.2, reason = "parts of the flight differ too much";
        end
        if reason ~= "", q = refused(name, reason, m, lag); return, end
        late = find(curve >= 0.9, 1); rise = NaN;
        if ~isempty(late), rise = lag(late) - lag(find(curve(1:late) < 0.1, 1, "last") + 1); end
        last = find(abs(curve - 1) > 0.05, 1, "last"); settle = Inf;
        if last <= lags, settle = lag(last + 1); end
        q = struct("size", name, "reason", reason, "lag_s", lag, "response", curve, "spread", spread, "rise_s", rise, ...
            "overshoot_pct", 100 * max(0, max(curve) - 1), "settle_s", settle, "end_value", mean(curve(end - floor(lags / 20):end)), ...
            "blocks", m, "command_rms", median(size_), "fit", fit);
    end
end

function q = refused(name, reason, blocks, lag)
    none = nan(size(lag));
    q = struct("size", name, "reason", reason, "lag_s", lag, "response", none, "spread", none, "rise_s", NaN, "overshoot_pct", NaN, ...
        "settle_s", NaN, "end_value", NaN, "blocks", blocks, "command_rms", NaN, "fit", NaN);
end
