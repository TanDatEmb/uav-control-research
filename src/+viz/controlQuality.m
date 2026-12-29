function f = controlQuality(report, options)
%CONTROLQUALITY Responses of every loop to a unit step, taken from one whole flight, with the standard step figures (issue #370).
%   f = viz.controlQuality(report, Visible = true) draws the report of eval.controlQuality in one window: rows are the axes, columns are
%   body rate, attitude, velocity and position. In every chart the blue shade is the density of the single responses of the flight,
%   darker where more of them pass, and the bold line is their average. Green: the 2 % band about the final value. Dotted: the
%   command. When the flight has small and large commands, shade, bold line and figures belong to the small ones and a thin
%   dashed line is the average of the large ones, where limits act. A chart without a curve says why (eval.averageStepResponse).
%   Figures: rise time 10 to 90 %, overshoot and settling time into 2 %, all about the final value as usual, and where that value
%   is in percent of the command: a loop may settle fast at a wrong value. In brackets the middle 80 % of the single responses;
%   these overlap, so it is no confidence interval. "+-" is one (95 %, largest along the curve), from leaving out one part of the
%   flight at a time; "too few to check": the flight cannot give it. The tracking error is the RMS over the whole flight.
%   Parent draws into a figure, tab or panel instead of a new window; f is then that parent.
    arguments
        report (1, 1) struct
        options.Visible (1, 1) logical = false
        options.Parent = []
    end
    ink = [0.24 0.29 0.35]; blue = [0.13 0.44 0.71]; dark = [0.05 0.20 0.40]; green = [0.23 0.60 0.33]; orange = [0.85 0.42 0.08]; paper = [0.97 0.97 0.98];
    f = options.Parent;
    if isempty(f)
        f = figure("Name", "Control quality", "Color", paper, "Position", [40 40 1800 1000], "Visible", options.Visible, "NumberTitle", "off", ...
            "MenuBar", "none", "ToolBar", "none");
        theme(f, "light");
    end
    grid4 = tiledlayout(uipanel(f, "Units", "normalized", "Position", [0 0.07 1 0.93], "BorderType", "none", "BackgroundColor", paper), 3, 4, ...
        "TileSpacing", "compact", "Padding", "compact");
    title(grid4, "Control quality: response to a step of 1", "FontSize", 16, "FontWeight", "bold", "Color", [0.12 0.23 0.37]);
    label = ["Roll rate", "Pitch rate", "Yaw rate"; "Roll", "Pitch", "Yaw"; "Velocity north", "Velocity east", "Velocity down"; ...
        "Position north", "Position east", "Position down"];
    for row = 1:3
        for kind = 1:4
            chart(report.loops(3 * (kind - 1) + row), label(kind, row));
        end
    end
    key = "shade: single responses of this flight, darker = more of them, bold: average, green: 2 % band about its final value, dotted: command";
    if ~isempty(findobj(grid4, "Type", "line", "LineStyle", "--")), key = key + ", dashed: average of the large commands"; end
    subtitle(grid4, key, "Color", ink);
    footer();

    function chart(loop, name)
        a = nexttile(grid4); hold(a, "on");
        shown = find([loop.step.reason] == "", 1);
        limits = [-0.15 1.45]; note = unique([loop.step([loop.step.reason] ~= "").reason], "stable")';
        if ~isempty(shown)
            c = loop.step(shown); limits(2) = max(1.45, 1.08 * max([loop.step.response], [], "all")); limits(1) = min(-0.15, min(c.response) - 0.05);
            shade(a, c, limits);
            patch(a, [0 0 1 1] * c.lag_s(end), c.final * [0.98 1.02 1.02 0.98], green, "FaceAlpha", 0.22, "EdgeColor", "none");
            for other = loop.step(shown + 1:end)
                if other.reason == "", plot(a, other.lag_s, other.response, "--", "Color", orange, "LineWidth", 1.1); end
            end
            plot(a, c.lag_s, c.response, "-", "Color", dark, "LineWidth", 2.4);
            note = figures(c, loop.look_back_s);
            if ~c.held && loop.kind ~= "position", note(end + 1) = "command never rests: wind possible"; end   % wind moves no position setpoint
            change = "setpoint change " + sprintf("%.3g ", 2 * c.command_size) + loop.unit;
            if shown == 2, change = "large commands only, " + change; end
            note = [change; note];
            for i = setdiff(1:numel(loop.step), shown)   % the other size, in one line
                b = loop.step(i); line_ = b.size + ": " + b.reason;
                if b.reason == "", line_ = b.size + ", " + sprintf("%.3g ", 2 * b.command_size) + loop.unit + ": " + sprintf("rise %.2f s, overshoot %.1f %%", b.rise_s, b.overshoot_pct); end
                note = [note; line_]; %#ok<AGROW>
            end
        end
        if isfinite(loop.error_rms), note = [note; "tracking error " + small(loop.error_rms) + loop.unit + " RMS"]; end
        yline(a, 1, ":", "Color", ink);
        xlim(a, [0 loop.look_back_s]); ylim(a, limits);
        text(a, 0.98, 0.04, join(note, newline), "Units", "normalized", "HorizontalAlignment", "right", "VerticalAlignment", "bottom", "FontSize", 9, "Color", ink, "Interpreter", "none");
        if isempty(shown), text(a, 0.5, 0.6, "no curve", "Units", "normalized", "HorizontalAlignment", "center", "Color", ink, "FontSize", 11); end
        title(a, name, "Color", ink); xlabel(a, "s"); grid(a, "on");
        set(a, "Color", "w", "XColor", ink, "YColor", ink, "GridColor", ink, "GridAlpha", 0.12, "FontSize", 9, "Box", "off", "Layer", "top");
    end

    function shade(a, c, limits)
        % Share of the single responses that pass each cell, drawn as opacity.
        n = size(c.single, 2); if n == 0, return, end
        cells = 150; wide = 300; at = linspace(0, c.lag_s(end), wide); height = diff(limits) / cells;
        y = reshape(interp1(c.lag_s, c.single, at), wide, n); count = zeros(cells, wide);
        for i = 1:n
            place = (y(:, i) - limits(1)) / height + 0.5; next = place([2:end, end]);
            for j = 1:wide   % a steep curve passes several cells in one column
                low = max(1, round(min(place(j), next(j)))); high = min(cells, round(max(place(j), next(j))));
                count(low:high, j) = count(low:high, j) + 1;
            end
        end
        count = conv2(count / n, [0.5; 1; 0.5], "same");
        image(a, "XData", at([1 end]), "YData", limits + [0.5 -0.5] * height, "CData", repmat(reshape(blue, 1, 1, 3), cells, wide), ...
            "AlphaData", 0.85 * min(1, count) .^ 0.6);
    end

    function t = figures(c, look)
        settle = sprintf("settling 2 %%  %.2f s", c.settle_s);
        if isinf(c.settle_s), settle = sprintf("not within 2 %% after %g s", look); end
        if isnan(c.settle_s), settle = "settling 2 %: too uncertain"; end
        over = "overshoot " + sprintf("%.1f %%", c.overshoot_pct); rise = "rise " + sprintf("%.2f s", c.rise_s);
        amount = size(c.single, 2) + " responses, " + c.blocks + " parts";
        if any(isfinite(c.spread))
            over = over + range(c.overshoot_range_pct, "%.1f"); rise = rise + range(c.rise_range_s, "%.2f");
            amount = amount + ", " + char(177) + sprintf("%.2f", max(c.spread));
        else
            amount = [amount; "too few to check"];
        end
        t = [rise; over; settle + sprintf(", at %.0f %% of the command", 100 * c.final); amount];
        t = replace(t, "NaN", "-");
    end

    function t = range(v, format)
        t = ""; if all(isfinite(v)), t = " (" + sprintf(format, v(1)) + " to " + sprintf(format, v(2)) + ")"; end
    end

    function t = small(x)
        t = sprintf("%.2g ", x); if x < 1e-3, t = "below 0.001 "; end
    end

    function t = limited(percent)
        t = sprintf("%.2f %% (%.1f s)", percent, percent / 100 * report.flight_s);
    end

    function footer()
        box = axes(uipanel(f, "Units", "normalized", "Position", [0 0 1 0.07], "BorderType", "none", "BackgroundColor", paper), "Position", [0.02 0 0.97 1]);
        axis(box, "off"); xlim(box, [0 1]); ylim(box, [0 1]);
        head = ["Time in flight", "A motor at its limit", "Torque not reached", "Motor movement", "RMS torque roll, pitch, yaw"];
        cells = [string(sprintf("%.1f s", report.flight_s)), limited(report.saturated_pct), limited(report.torque_missed_pct), ...
            sprintf("%.2f per s", report.motor_movement), sprintf("%.3f, %.3f, %.3f", report.torque_rms)];
        for i = 1:5
            text(box, 0.2 * (i - 1), 0.72, head(i), "Color", ink, "FontSize", 9);
            text(box, 0.2 * (i - 1), 0.32, replace(cells(i), "NaN", "-"), "Color", [0.12 0.23 0.37], "FontSize", 12, "FontWeight", "bold");
        end
    end
end
