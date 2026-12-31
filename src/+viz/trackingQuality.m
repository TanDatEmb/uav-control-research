function f = trackingQuality(report, options)
%TRACKINGQUALITY How well any flight followed its setpoints, loop by loop, with or without steps (issue #397).
%   f = viz.trackingQuality(report, Visible = true) draws the report of eval.controlQuality. Every loop has a chart of the setpoint
%   (dashed) and the estimate (blue) over the flight, a chart of the error below it, and its numbers. At the bottom a strip shows when a
%   motor was at its limit and when the torque setpoint was not reached. Step figures (rise, overshoot, settling) appear only when the
%   flight holds steps that eval.averageStepResponse can read; else the line says why, with the numbers of this flight. A heading that
%   turns several times is drawn within +-180 deg, with a break at the jump; its error is the one of the report.
%   Parent draws into a figure, tab or panel instead of a new window; f is then that parent.
    arguments
        report (1, 1) struct
        options.Visible (1, 1) logical = false
        options.Parent = []
    end
    ink = [0.24 0.29 0.35]; blue = [0.13 0.44 0.71]; orange = [0.85 0.42 0.08]; paper = [0.97 0.97 0.98]; head = [0.12 0.23 0.37];
    f = options.Parent;
    if isempty(f)
        f = figure("Name", "Control quality, tracking", "Color", paper, "Position", [40 40 1800 1000], "Visible", options.Visible, ...
            "NumberTitle", "off", "MenuBar", "none", "ToolBar", "none");
        theme(f, "light");
    end
    outer = tiledlayout(uipanel(f, "Units", "normalized", "Position", [0 0.07 1 0.93], "BorderType", "none", "BackgroundColor", paper), ...
        11, 4, "TileSpacing", "compact", "Padding", "compact");
    title(outer, "Control quality: tracking of every loop over the whole flight", "FontSize", 16, "FontWeight", "bold", "Color", head);
    subtitle(outer, "dashed: setpoint, blue: estimate, orange: error (estimate minus setpoint); the grey part of the strip below is the time on the ground", "Color", ink);
    label = ["Roll rate", "Pitch rate", "Yaw rate"; "Roll", "Pitch", "Yaw"; "Velocity north", "Velocity east", "Velocity down"; ...
        "Position north", "Position east", "Position down"];
    span = [NaN NaN]; tl = report.timeline;
    if any(tl.flying), span = tl.time_s([find(tl.flying, 1), find(tl.flying, 1, "last")])'; end
    shared = gobjects(1, 0);
    for row = 1:3
        for kind = 1:4
            cell_ = tiledlayout(outer, 6, 1, "TileSpacing", "none", "Padding", "none");
            cell_.Layout.Tile = (3 * (row - 1)) * 4 + kind; cell_.Layout.TileSpan = [3 1];
            chart(cell_, report.loops(3 * (kind - 1) + row), label(kind, row));
        end
    end
    strip();
    linkaxes(shared, "x"); if all(isfinite(span)), xlim(shared(1), span + [-1 1]); end
    footer();

    function chart(cell_, loop, name)
        t = loop.trace; a = nexttile(cell_, [2 1]); hold(a, "on");
        [ts, setpoint] = deal(t.time_s, t.setpoint); [te, estimate] = deal(t.time_s, t.estimate);
        if loop.kind == "attitude" && loop.axis == 3, [ts, setpoint] = wrapped(ts, setpoint); [te, estimate] = wrapped(te, estimate); end
        plot(a, ts, setpoint, "--", "Color", ink, "LineWidth", 1.1); plot(a, te, estimate, "-", "Color", blue, "LineWidth", 1.3);
        title(a, name + "  (" + loop.unit + ")", "Color", ink, "FontSize", 10); dress(a); a.XTickLabel = [];
        both = [estimate(:); setpoint(:)]; both = both(isfinite(both));
        if isempty(both)   % no finite sample of the estimate or the setpoint: a flight too short to judge (#411)
            low = 0; high = 0;
            text(a, 0.5, 0.5, "no sample in flight to draw", "Units", "normalized", "HorizontalAlignment", "center", "FontSize", 10, "Color", ink);
        else
            low = min(both); high = max(both);
        end
        ylim(a, (low + high) / 2 + 0.58 * max(high - low, 4 * loop.least) * [-1 1]);
        b = nexttile(cell_, [1 1]); hold(b, "on");
        plot(b, t.time_s, t.error, "-", "Color", orange, "LineWidth", 0.9); yline(b, 0, "-", "Color", ink);
        bound = max([max(abs(t.error), [], "omitnan"), loop.least / 2]);
        ylim(b, 1.15 * bound * [-1 1]); dress(b); ylabel(b, "error", "FontSize", 8); xlabel(b, "s", "FontSize", 8);
        shared(end + 1) = a; shared(end + 1) = b; %#ok<AGROW>
        d = nexttile(cell_, 4, [3 1]); axis(d, "off"); xlim(d, [0 1]); ylim(d, [0 1]);
        text(d, 0, 0.78, join(words(loop), newline), "Units", "normalized", "VerticalAlignment", "top", "FontSize", 9, "Color", ink, "Interpreter", "none");
    end

    function [t, x] = wrapped(t, x)
        % Within +-180 deg, with a gap where the heading passes the jump: a point of NaN between the two samples.
        x = mod(x + 180, 360) - 180; jump = find(abs(diff(x)) > 180);
        for k = flip(jump(:))'
            t = [t(1:k); mean(t(k:k + 1)); t(k + 1:end)]; x = [x(1:k); NaN; x(k + 1:end)];
        end
    end

    function t = words(loop)
        u = loop.unit;
        if ~isfinite(loop.error_rms)
            t = "no sample in flight with a setpoint"; return
        end
        t = sprintf("error RMS %s, mean %s, largest %s %s", num(loop.error_rms), num(loop.error_mean), num(loop.error_max), u);
        t(2) = "setpoint range " + num(loop.set_range) + " " + u + ", " + sprintf("%.0f %% of the flight in motion", loop.moving_pct);
        t(3) = "error RMS holding " + num(loop.hold_rms) + ", while moving " + num(loop.move_rms) + " " + u;
        t = replace(t, "NaN", "-");
        t(4) = lagLine(loop.lag_s);
        t(5) = stepLine(loop);
    end

    function s = lagLine(lag)
        if isnan(lag), s = "delay: less than 3 s of motion to judge"; elseif isinf(lag), s = "delay: more than 1.5 s behind the setpoint";
        elseif lag == 0, s = "estimate follows the setpoint with no delay of 10 ms or more";
        else, s = sprintf("estimate follows the setpoint %.2f s late", lag); end
    end

    function s = stepLine(loop)
        shown = find([loop.step.reason] == "", 1);
        if ~isempty(shown)
            c = loop.step(shown); settle = sprintf("settling %.2f s", c.settle_s);
            if isinf(c.settle_s), settle = "not settled"; elseif isnan(c.settle_s), settle = "settling not judged"; end
            s = sprintf("step figures (%s steps): rise %.2f s, overshoot %.1f %%, ", c.size, c.rise_s, c.overshoot_pct) + settle;
            s = replace(s, "NaN", "-"); return
        end
        why = loop.step(1).reason;
        switch why
            case "no command on this axis", s = "no step figures: no step of the setpoint on this axis";
            case "command too small", s = sprintf("no step figures: steps smaller than %s %s", num(loop.least), loop.unit);
            case "flight too short", s = "no step figures: flight too short";
            case "setpoint moves without a command", s = "no step figures: the setpoint moved by itself (outer loop or wind)";
            case "command does not explain the motion", s = "no step figures: motion is more than the command explains";
            case "motion does not follow the command", s = "no step figures: the loop did not follow the command";
            case "parts of the flight differ too much", s = "no step figures: the steps differ too much for one average";
            case "command does not show the whole response", s = "no step figures: steps too short to show the whole response";
            otherwise, s = "no step figures: " + why;
        end
    end

    function strip()
        a = nexttile(outer, 37, [2 4]); hold(a, "on");
        for i = 1:3
            switch i
                case 1, on = ~tl.flying; name = "on the ground"; color = [0.6 0.6 0.6];
                case 2, on = tl.at_limit; name = "a motor at its limit"; color = orange;
                case 3, on = tl.torque_missed; name = "torque setpoint not reached"; color = [0.7 0.15 0.15];
            end
            mark(a, tl.time_s, on, 3 - i, color); if ~any(on), name = name + ": never"; end
            text(a, 0.005, (3.5 - i) / 3, name, "Units", "normalized", "HorizontalAlignment", "left", "FontSize", 9, "Color", ink, "BackgroundColor", [1 1 1 0.7]);
        end
        ylim(a, [0 3]); yticks(a, []); xlabel(a, "s"); dress(a); shared(end + 1) = a;
    end

    function mark(a, t, on, level, color)
        t = t(:); edge = diff([false; on(:); false]); from = find(edge == 1); to = find(edge == -1) - 1;
        if isempty(from) || numel(t) < 2, return, end
        dt = median(diff(t)); x = [t(from)'; t(to)' + dt; t(to)' + dt; t(from)'];
        patch(a, x, repmat(level + [0.1; 0.1; 0.9; 0.9], 1, numel(from)), color, "EdgeColor", "none", "FaceAlpha", 0.8);
    end

    function dress(a)
        grid(a, "on"); set(a, "Color", "w", "XColor", ink, "YColor", ink, "GridColor", ink, "GridAlpha", 0.12, "FontSize", 8, "Box", "off", "Layer", "top");
    end

    function t = num(x)
        a = abs(x);
        if a >= 100, t = sprintf("%.0f", x); elseif a >= 10, t = sprintf("%.1f", x); elseif a >= 0.1, t = sprintf("%.2f", x);
        elseif a >= 1e-3, t = sprintf("%.3f", x); else, t = "0"; end
    end

    function footer()
        box = axes(uipanel(f, "Units", "normalized", "Position", [0 0 1 0.07], "BorderType", "none", "BackgroundColor", paper), "Position", [0.02 0 0.97 1]);
        axis(box, "off"); xlim(box, [0 1]); ylim(box, [0 1]);
        names = ["Time in flight", "A motor at its limit", "Torque not reached", "Motor movement", "RMS torque roll, pitch, yaw"];
        lim = @(p) sprintf("%.2f %% (%.1f s)", p, p / 100 * report.flight_s);
        cells = [string(sprintf("%.1f s", report.flight_s)), lim(report.saturated_pct), lim(report.torque_missed_pct), ...
            sprintf("%.2f per s", report.motor_movement), sprintf("%.3f, %.3f, %.3f", report.torque_rms)];
        for i = 1:5
            text(box, 0.2 * (i - 1), 0.72, names(i), "Color", ink, "FontSize", 9);
            text(box, 0.2 * (i - 1), 0.32, replace(cells(i), "NaN", "-"), "Color", head, "FontSize", 12, "FontWeight", "bold");
        end
    end
end
