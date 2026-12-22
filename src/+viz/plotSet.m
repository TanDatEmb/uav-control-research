function result = plotSet(log, options)
%PLOTSET Standard 9-panel plot set of a run_flight log, PX4 Flight Review order (ADR-0006 D63, issue #101).
%   result = viz.plotSet(log) draws the panels of viz.plotData(log) in one figure (3x3, row by row) and returns
%   result.figure, result.axes (1x9) and result.panels (the plotted data). Angles are in degrees only; solid lines
%   are the estimate or actuator value, dashed lines the setpoint.
%   viz.plotSet(log, ExportFolder = folder) also writes plot_set.png and plot_set.pdf (vector) there; the folder
%   is created if missing. Visible = true shows the figure (default false, for batch runs).
%   Reads estimate, setpoint and actuator topics only (no truth topic, AGENTS.md rule 7).
    arguments
        log (1, 1) struct
        options.ExportFolder (1, 1) string = ""
        options.Visible (1, 1) logical = false
    end
    panels = viz.plotData(log);
    visible = "off";
    if options.Visible, visible = "on"; end
    fig = figure("Visible", visible, "Units", "pixels", "Position", [100 100 1500 1000], "Color", "w");
    layout = tiledlayout(fig, 3, 3, "TileSpacing", "compact", "Padding", "compact");
    axesList = gobjects(1, numel(panels));
    for k = 1:numel(panels)
        ax = nexttile(layout);
        axesList(k) = ax;
        hold(ax, "on");
        panel = panels(k);
        hasEstimate = any([panel.series.kind] == "estimate");
        colors = lines(max(1, nnz([panel.series.kind] == "estimate")) + ~hasEstimate * numel(panel.series));
        nEstimate = 0;
        for j = 1:numel(panel.series)
            s = panel.series(j);
            if s.kind == "estimate"
                nEstimate = nEstimate + 1;
                style = "-";
            else
                style = "--";
            end
            if hasEstimate
                color = colors(max(1, nEstimate), :);   % a setpoint takes the colour of its estimate
            else
                color = colors(j, :);                   % setpoint-only panels: one colour per line
            end
            for c = 1:size(s.y, 2)
                if panel.stairs
                    stairs(ax, s.t_s, s.y(:, c), style, "Color", color, "DisplayName", s.name);
                else
                    plot(ax, s.t_s, s.y(:, c), style, "Color", color, "DisplayName", s.name);
                end
            end
        end
        title(ax, panel.title);
        xlabel(ax, "time, s");
        ylabel(ax, panel.ylabel);
        grid(ax, "on");
        if numel(panel.series) > 1 && k ~= 8 && k ~= 9
            legend(ax, "Location", "best", "Box", "off");
        end
    end
    result = struct("figure", fig, "axes", axesList, "panels", panels);
    if options.ExportFolder ~= ""
        if ~isfolder(options.ExportFolder), mkdir(options.ExportFolder); end
        exportgraphics(fig, fullfile(options.ExportFolder, "plot_set.png"), "Resolution", 150);
        exportgraphics(fig, fullfile(options.ExportFolder, "plot_set.pdf"), "ContentType", "vector");
    end
end
