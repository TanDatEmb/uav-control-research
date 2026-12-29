function r = averageStepResponse(time_s, command, response, usable, told, look_back_s, least)
%AVERAGESTEPRESPONSE Average response to a unit step of the command, estimated from a whole flight (issue #370).
%   r = eval.averageStepResponse(time_s, command, response, usable, told, look_back_s, least) takes Nx1 columns on an even time
%   grid (s): the setpoint and the measurement of one loop (same unit), usable (logical, false where the loop does not run
%   or the setpoint is not finite) and told (logical, true at a sample where the mission changed a command that moves this setpoint). look_back_s is the
%   length of the response, least the smallest command that counts (its unit); the size of a
%   command is half the range of the setpoint in a part of the flight.
%   Method: the response is a sum of unit step responses, one for every change of the command, plus an offset per block. The
%   unit step response is a line through 30 knots, dense at the start and zero at lag 0, found by least squares with a small
%   penalty on its curvature. The flight is cut in blocks of three look-backs. Every block has a weight by the size of its command, else one
%   large step decides alone. Samples count only when the whole look-back before them is usable, blocks only when the mission
%   changed a command in or at most 7 s before them: that long the outer loops still move the setpoints of the inner ones.
%   The method assumes a linear loop. Limits make the response depend on the size of the command: when the sizes of the
%   blocks are at least 3 times apart, small and large commands are estimated apart and r has two elements. Fields:
%     size            "all", "small" or "large"
%     reason          "" for a curve that can be trusted, else why there is none; then every value below but blocks is NaN or empty
%     lag_s, response   the curve (columns), the command is 1
%     spread          95 % band (+-) of the average, from leaving out one block at a time (NaN if the
%                     flight needs every block, or one of them, to show a known response)
%     single          single responses, one per column: the same estimate from short windows alone (two look-backs long, one every
%                     eighth of a look-back, so neighbours share data); a window that cannot show a known response is left out
%     final           final value, the mean of the last tenth of the curve; the figures below are standard step figures about it
%     rise_s          from 10 to 90 % of the final value
%     overshoot_pct   peak above the final value, percent of it, at least 0
%     settle_s        time after which the curve stays within 2 % of the final value; Inf if it is still outside or enters only in the
%                     last tenth; NaN if the spread there is more than 2 %, or without a
%                     spread if the curve misses more than 2 % (RMS) of the motion: too uncertain to judge
%     steady_error_pct   command minus final value, percent of the command
%     rise_range_s, overshoot_range_pct   1x2, the middle 80 % of the single responses
%     blocks          number of blocks with a command
%     command_size     median size of the command in the blocks
%     fit             share of the measurement that the curve of the other blocks explains (of its own curve where spread is NaN)
%     held            true if the mission also held its command for a while: only then is it checked that wind did not move the setpoint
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
    Knots = 30; Rest_s = 7; Unseen = "command does not show the whole response";
    shown_s = look_back_s; look_back_s = look_back_s / 0.95;   % the end of the curve is the least certain: estimated, not returned
    step = (time_s(end) - time_s(1)) / (n - 1);
    group = max(1, round(look_back_s / 200 / step));   % samples per bin
    bins = floor(n / group);
    lags = round(look_back_s / (group * step));        % bins per look-back
    lag = (0:lags)' * group * step; shown = 1:round(shown_s / (group * step)) + 1;
    if lags < Knots || bins < 2 * lags
        r = refused("all", "flight too short", 0, lag(shown)); return
    end
    command(~usable) = 0; response(~usable) = 0;
    u = bin(command); y = bin(response); good = bin(double(usable)) == 1;
    row = filter(ones(lags + 2, 1), 1, double(~good)) < 0.5 & (1:bins)' > lags + 1;
    commanded = filter(ones(max(lags, round(Rest_s / (group * step))) + 1, 1), 1, double(bin(double(told)) > 0)) > 0.5;

    knots = lag(end) * ((0:Knots)' / Knots) .^ 1.5;
    shape = interp1(knots, eye(Knots + 1), lag); shape(:, 1) = [];   % zero at lag 0
    seen = shape(shown, :);
    bend = diff(eye(Knots + 1), 2); bend(:, 1) = [];
    smooth = 1e-2 * (bend' * bend) + 1e-9 * eye(Knots);
    x = zeros(bins, Knots); change = [0; diff(u)];
    for k = 1:Knots, x(:, k) = filter(shape(:, k), 1, change); end
    x(lags + 2:end, end) = x(lags + 2:end, end) + u(1:bins - lags - 1);   % older changes: the last value of the curve

    tail = floor(0.9 * (numel(shown) - 1)) + 1:numel(shown);   % the last tenth: final value

    windows = struct("curve", {}, "amp", {});
    known = [1 - exp(-knots(2:end) / lag(end) ./ [0.03 0.1 0.25]), ...   % three first orders and one that oscillates
        1 - exp(-knots(2:end) / lag(end) / 0.1) .* cos(2 * pi * knots(2:end) / lag(end) / 0.4)];
    for first = 1:max(1, round(lags / 8)):bins
        in = (first:min(first + 2 * lags - 1, bins))'; in = in(row(in));
        if numel(in) < lags || ~any(commanded(in)) || size_(in) < least, continue, end
        a = x(in, :) - mean(x(in, :), 1); b = y(in) - mean(y(in)); G1 = a' * a;
        if ~(trace(G1) > 0), continue, end
        c1 = (G1 + trace(G1) / Knots * smooth) \ [a' * b, G1 * known];
        if max(abs(seen * (c1(:, 2:end) - known)), [], "all") > 0.1 || sum((b - a * c1(:, 1)) .^ 2) > 0.3 * sum(b .^ 2), continue, end
        windows(end + 1) = struct("curve", seen * c1(:, 1), "amp", size_(in)); %#ok<AGROW>
    end

    block = struct("G", {}, "g", {}, "yy", {}, "amp", {});
    for first = 1:3 * lags:bins
        in = (first:min(first + 3 * lags - 1, bins))'; in = in(row(in));
        if numel(in) < lags / 2 || ~any(commanded(in)), continue, end
        a = x(in, :) - mean(x(in, :), 1); b = y(in) - mean(y(in));
        if ~any(a, "all"), continue, end
        weight = 1 / (numel(in) * max(size_(in), least) ^ 2);   % a block that sees only the first moments of a step stays weak
        block(end + 1) = struct("G", weight * (a' * a), "g", weight * (a' * b), "yy", weight * (b' * b), "amp", size_(in)); %#ok<AGROW>
    end
    quiet = 0;   % what the setpoint does while the mission holds
    edges = diff([false; row & ~commanded; false]); from = find(edges == 1); to = find(edges == -1) - 1;
    long = find(to - from >= lags / 4)'; held = any(to - from >= max(lags, 2 / (group * step)));
    for i = long, quiet = max(quiet, (max(u(from(i):to(i))) - min(u(from(i):to(i)))) / 2); end
    if isempty(block), r = refused("all", "no command on this axis", 0, lag(shown)); return, end
    amp = [block.amp];
    if max(amp) < least, r = refused("all", "command too small", 0, lag(shown)); return, end
    has = amp >= max([least, 3 * quiet, 0.02 * max(amp)]);
    if ~any(has), r = refused("all", "setpoint moves without a command", 0, lag(shown)); return, end
    windows = windows([windows.amp] >= min(amp(has)));
    block = block(has); amp = amp(has);
    if max(amp) >= 3 * min(amp)
        middle = sqrt(max(amp) * min(amp));
        r = [solve(block(amp <= middle), "small", windows([windows.amp] <= middle)), ...
            solve(block(amp > middle), "large", windows([windows.amp] > middle))];
        if r(1).reason == Unseen, r = r(2); r.size = "all"; end   % no small commands, only the slow ends of large ones
    else
        r = solve(block, "all", windows);
    end

    function a = size_(in)
        part = u(in(1) - lags:in(end));   % the look-back too: its changes make the motion of these samples
        a = (max(part) - min(part)) / 2;
    end

    function v = bin(v)
        v = mean(reshape(v(1:group * bins), group, bins), 1)';
    end

    function e = miss(G)   % would these commands show a known response?
        e = max(abs(seen * ((G + trace(G) / Knots * smooth) \ (G * known) - known)), [], "all");
    end

    function q = solve(b, name, parts)
        m = numel(b); G = zeros(Knots); g = zeros(Knots, 1); yy = 0;
        for i = 1:m, G = G + b(i).G; g = g + b(i).g; yy = yy + b(i).yy; end
        penalty = trace(G) / Knots * smooth;
        c = (G + penalty) \ g; curve = seen * c; missed = miss(G);
        spread = nan(numel(shown), 1); fit = 1 - (yy - 2 * c' * g + c' * G * c) / yy;
        other = zeros(numel(shown), 0); left = 0; total = 0;
        for i = 1:m
            rest = G - b(i).G; if m == 1 || miss(rest) > 0.05, break, end   % the other blocks alone cannot show the response
            d = (rest + trace(rest) / Knots * smooth) \ (g - b(i).g); other(:, end + 1) = seen * d; %#ok<AGROW>
            left = left + b(i).yy - 2 * d' * b(i).g + d' * b(i).G * d; total = total + b(i).yy;
        end
        checked = m > 1 && size(other, 2) == m;   % every block can be left out, else nothing checks the one that decides
        if checked
            sure = sqrt((m - 1) * (1 / betaincinv(0.05, (m - 1) / 2, 0.5) - 1));   % 95 % of Student's distribution: large for few blocks
            spread = sure * sqrt((m - 1) / m * sum((other - mean(other, 2)) .^ 2, 2)); fit = 1 - left / total;
        end
        ratio = median([b.amp]) / quiet;   % command over what the setpoint does while the mission holds
        reason = "";
        if missed > 0.05, reason = Unseen;
        elseif ~checked && ratio < 10, reason = "setpoint moves without a command";
        elseif ~(fit >= 0.7) || (~checked && ~(fit >= 0.97)), reason = "command does not explain the motion";
        elseif mean(curve(tail)) < 0.2, reason = "motion does not follow the command";
        elseif checked && max(spread) > 0.2, reason = "parts of the flight differ too much";
        end
        if reason ~= "", q = refused(name, reason, m, lag(shown)); return, end
        single = [parts.curve]; if isempty(single), single = zeros(numel(shown), 0); end
        [rise, over, settle, final] = figures(curve);
        after = find(lag(shown) >= min(settle, lag(shown(end))));
        if any(spread(after) > 0.02 * final) || (~checked && 1 - fit > 0.02 ^ 2), settle = NaN; end
        ranges = nan(2, size(single, 2));
        for i = 1:size(single, 2), [ranges(1, i), ranges(2, i)] = figures(single(:, i)); end
        q = struct("size", name, "reason", reason, "lag_s", lag(shown), "response", curve, "spread", spread, "single", single, ...
            "final", final, ...
            "rise_s", rise, "overshoot_pct", over, "settle_s", settle, "steady_error_pct", 100 * (1 - final), ...
            "rise_range_s", middle80(ranges(1, :)), "overshoot_range_pct", middle80(ranges(2, :)), ...
            "blocks", m, "command_size", median([b.amp]), "fit", fit, "held", held);
    end

    function [rise, over, settle, final] = figures(h)
        last = tail(1); final = mean(h(tail)); rise = NaN; over = NaN; settle = NaN;
        if ~(final > 0.05), return, end   % no response in the direction of the command
        h = h / final; top = find(h >= 0.9, 1);
        rise = lag(top) - lag(find(h(1:top) < 0.1, 1, "last") + 1);
        over = 100 * max(0, max(h) - 1);
        outside = find(abs(h - 1) > 0.02, 1, "last"); settle = Inf;
        if outside < last, settle = lag(outside + 1); end
    end
end

function v = middle80(x)
    x = sort(x(isfinite(x))); v = [NaN NaN];
    if numel(x) >= 3, v = x(round([0.1 0.9] * (numel(x) - 1)) + 1); end
end

function q = refused(name, reason, blocks, lag)
    none = nan(size(lag));
    q = struct("size", name, "reason", reason, "lag_s", lag, "response", none, "spread", none, "single", zeros(numel(lag), 0), ...
        "final", NaN, "rise_s", NaN, "overshoot_pct", NaN, "settle_s", NaN, "steady_error_pct", NaN, "rise_range_s", [NaN NaN], ...
        "overshoot_range_pct", [NaN NaN], "blocks", blocks, "command_size", NaN, "fit", NaN, "held", false);
end
