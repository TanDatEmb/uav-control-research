function f = controlQualityPages(report, options)
%CONTROLQUALITYPAGES The two pages of control quality as tabs: tracking of every loop first, step responses second (issue #397).
%   f = viz.controlQualityPages(report, Visible = true) draws the report of eval.controlQuality in a new window with two tabs,
%   "Control quality" (viz.trackingQuality, for any flight) and "Step responses" (viz.controlQuality, from the steps of the flight).
%   Parent is a uitabgroup that gets the two tabs, for example the one of viz.flightAnalysis; f is then that tab group. Without
%   Parent f is the new window.
    arguments
        report (1, 1) struct
        options.Visible (1, 1) logical = false
        options.Parent = []
    end
    paper = [0.97 0.97 0.98];
    f = options.Parent; group = f;
    if isempty(f)
        f = figure("Name", "Control quality", "Color", paper, "Position", [40 40 1800 1000], "Visible", options.Visible, "NumberTitle", "off", ...
            "MenuBar", "none", "ToolBar", "none");
        theme(f, "light"); group = uitabgroup(f);
    end
    viz.trackingQuality(report, Parent = uitab(group, "Title", "Control quality", "BackgroundColor", paper));
    viz.controlQuality(report, Parent = uitab(group, "Title", "Step responses", "BackgroundColor", paper));
end
