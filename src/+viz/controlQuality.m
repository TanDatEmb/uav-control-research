function f = controlQuality(reports, names, options)
%CONTROLQUALITY Average step response of every loop and the main numbers, for one flight or to compare several (issue #370).
%   f = viz.controlQuality(reports, names, Visible = true) draws 1 to 4 reports of eval.controlQuality in one window: rows are the
%   axes, columns are body rate, attitude, velocity and position, colours are the flights. names has one text per report.
%   Solid: all or small commands. Dashed: large commands, where limits act. Band: two standard errors of the average. Dotted:
%   the command. A chart without a curve says why (eval.averageStepResponse). The numbers in a chart belong to the solid curve;
%   the error is the RMS over the whole flight. Compare controllers on the same mission only: a line says so if the times of the
%   commands differ.
%   Parent draws into a figure, tab or panel instead of a new window; f is then that parent.
    arguments
        reports (1, :) struct {mustBeNonempty}
        names (1, :) string = "flight " + (1:numel(reports))
        options.Visible (1, 1) logical = false
        options.Parent = []
    end
    if numel(reports) > 4 || numel(names) ~= numel(reports)
        error("viz:input", "1 to 4 reports, with one name each.");
    end
    ink = [0.24 0.29 0.35]; color = [0.13 0.44 0.71; 0.90 0.49 0.13; 0.23 0.60 0.33; 0.58 0.40 0.70]; paper = [0.97 0.97 0.98];
    f = options.Parent; several = numel(reports) > 1;
    if isempty(f)
        f = figure("Name", "Control quality", "Color", paper, "Position", [40 40 1800 1000], "Visible", options.Visible, "NumberTitle", "off");
        theme(f, "light");
    end
    low = 0.05 + 0.028 * numel(reports);
    grid4 = tiledlayout(uipanel(f, "Units", "normalized", "Position", [0 low 1 1 - low], "BorderType", "none", "BackgroundColor", paper), 3, 4, ...
        "TileSpacing", "compact", "Padding", "compact");
    title(grid4, "Control quality: average response to a step of 1", "FontSize", 16, "FontWeight", "bold", "Color", [0.12 0.23 0.37]);
    subtitle(grid4, "solid: small commands or all, dashed: large commands, band: 2 standard errors, dotted: command", "Color", ink);
    label = ["Roll rate", "Pitch rate", "Yaw rate"; "Roll", "Pitch", "Yaw"; "Velocity north", "Velocity east", "Velocity down"; ...
        "Position north", "Position east", "Position down"];
    for row = 1:3
        for kind = 1:4
            chart(3 * (kind - 1) + row, label(kind, row));
        end
    end
    footer();

    function chart(k, name)
        a = nexttile(grid4); hold(a, "on"); m = numel(reports); top = 1.3; bottom = -0.1; drawn = false;
        for i = 1:m
            for c = reports(i).loops(k).step
                if c.reason ~= "", continue, end
                drawn = true; style = "-"; width = 1.8;
                if c.size == "large", style = "--"; width = 1.2; end
                if all(isfinite(c.spread))
                    patch(a, [c.lag_s; flip(c.lag_s)], [c.response - c.spread; flip(c.response + c.spread)], color(i, :), "FaceAlpha", 0.14, "EdgeColor", "none");
                end
                plot(a, c.lag_s, c.response, style, "Color", color(i, :), "LineWidth", width);
                top = max(top, 1.05 * max(c.response)); bottom = min(bottom, min(c.response) - 0.05);
            end
        end
        range = top - bottom; bottom = bottom - 0.1 * m * range;   % room for the numbers
        yline(a, 1, ":", "Color", ink);
        xlim(a, [0 reports(1).loops(k).look_back_s]); ylim(a, [bottom top]);
        for i = 1:m
            text(a, 0.985, 0.04 + 0.075 * (m - i), numbers(reports(i).loops(k)), "Units", "normalized", "HorizontalAlignment", "right", ...
                "VerticalAlignment", "bottom", "FontSize", 8.5, "Color", color(i, :), "Interpreter", "none");
        end
        if ~drawn, text(a, 0.5, 0.6, "no curve", "Units", "normalized", "HorizontalAlignment", "center", "Color", ink); end
        title(a, name, "Color", ink); xlabel(a, "s"); grid(a, "on");
        set(a, "Color", "w", "XColor", ink, "YColor", ink, "GridColor", ink, "GridAlpha", 0.12, "FontSize", 9, "Box", "off");
    end

    function line = numbers(loop)
        c = loop.step(1); line = c.reason;
        if line == ""
            line = "rise " + number(c.rise_s, "%.2f s", "-") + ", over " + sprintf("%.0f %%", c.overshoot_pct) + ", settled " ...
                + number(c.settle_s, "%.2f s", "> " + loop.look_back_s + " s");
            if c.blocks == 1, line = line + " (one part)"; end
        elseif numel(loop.step) > 1, line = "small: " + line;
        end
        if isfinite(loop.error_rms), line = line + ", error " + sprintf("%.2g ", loop.error_rms) + loop.unit; end
    end

    function t = number(v, format, otherwise)
        t = otherwise; if isfinite(v), t = sprintf(format, v); end
    end

    function footer()
        box = axes(uipanel(f, "Units", "normalized", "Position", [0 0 1 low], "BorderType", "none", "BackgroundColor", paper), "Position", [0.02 0 0.97 1]);
        axis(box, "off"); m = numel(reports); xlim(box, [0 1]); ylim(box, [0 m + 1.4]);
        head = ["", "Time in flight", "A motor at its limit", "Torque not reached", "Motor movement", "RMS torque roll, pitch, yaw"];
        x = [0 0.18 0.32 0.47 0.62 0.77];
        text(box, x, repmat(m + 0.75, 1, 6), head, "Color", ink, "FontSize", 9);
        for i = 1:m
            r = reports(i); shown = names(i); if ~several, shown = "This flight"; end
            cells = [shown, sprintf("%.1f s", r.flight_s), sprintf("%.2f %% of the time", r.saturated_pct), ...
                sprintf("%.2f %% of the time", r.torque_missed_pct), sprintf("%.2f per s", r.motor_movement), sprintf("%.3f, %.3f, %.3f", r.torque_rms)];
            text(box, x, repmat(m - i + 0.6, 1, 6), replace(cells, "NaN", "-"), "Color", color(i, :), "FontSize", 11, "FontWeight", "bold", "Interpreter", "none");
        end
        same = true;
        for i = 2:m, same = same && isequal(round(reports(i).command_times_s, 2), round(reports(1).command_times_s, 2)); end
        if ~same, subtitle(grid4, "The commands of these flights differ in time: do not compare the controllers with this page", "Color", [0.75 0.2 0.15]); end
    end
end
