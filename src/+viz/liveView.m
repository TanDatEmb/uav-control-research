function fig = liveView(action, view, hubs, spin, max_rpm)
%LIVEVIEW Window with the vehicle in 3D, the artificial horizon, height and motors while the model runs.
%   viz.liveView("open", [], hubs, spin, max_rpm) opens or resets it (hubs 3xN in FRD, m); viz.liveView("draw", view) shows one
%   sample of viz.flightReadout. MATLAB graphics only, no toolbox. Without a window "draw" does nothing.
%   viz.liveView("start") begins a paced run: from then on a sample is drawn only when the run is not behind real time by more
%   than 50 ms and the last drawing is at least 1/30 s of simulated time back; the others only extend the trail.
%   viz.liveView("finish") shows the last sample at the end of the run. A drawing costs about 10 ms of wall time that pacing
%   does not take back, so drawing every sample lost 4.7 s in a 10 s flight (#249).
%   The path and the height curve show the last 9 to 10 minutes, so an endless flight does not get slower (#316).
    persistent h
    fig = [];
    if action == "start"
        if ~isempty(h) && isgraphics(h.fig), h.armed = true; h.clock = []; h.drawn = -Inf; h.last = []; end   % the clock starts at the first sample, not at the compile
        return
    end
    if action == "finish"   % the end of the run: the last sample is always shown
        if ~isempty(h) && isgraphics(h.fig) && h.armed && ~isempty(h.last) && h.last(1) > h.drawn
            h.trail(end, :) = []; h.time(end) = []; h.height(end, :) = [];
            h.armed = false;
            fig = viz.liveView("draw", h.last);
        end
        if ~isempty(h) && isgraphics(h.fig), h.armed = false; end
        return
    end
    if action == "draw"
        if isempty(h) || ~isgraphics(h.fig), return, end
        h.last = view;
        h.trail(end + 1, :) = view(2:4)'; h.time(end + 1) = view(1); h.height(end + 1, :) = [-view(4), -view(11)];
        if h.time(1) < view(1) - 600   % cut a minute at a time, not at every sample
            old = h.time < view(1) - 540; h.trail(old, :) = []; h.time(old) = []; h.height(old, :) = [];
        end
        if h.armed && isempty(h.clock), h.clock = tic; h.t0 = view(1); end
        if h.armed
            if toc(h.clock) - (view(1) - h.t0) > 0.05 || view(1) - h.drawn < 1 / 30, return, end
            h.drawn = view(1);
        end
        draw(h, view);
        n = numel(h.time);
        set(h.path, "XData", h.trail(:, 1), "YData", h.trail(:, 2), "ZData", h.trail(:, 3));
        set(h.heightLine, "XData", h.time, "YData", h.height(:, 1)); set(h.targetLine, "XData", h.time, "YData", h.height(:, 2));
        if n > 1, xlim(h.strip, h.time(1) + [0, max(10, h.time(end) - h.time(1))]); ylim(h.strip, [-0.2, max(4, 1.1 * max(h.height, [], "all"))]); end
        drawnow limitrate
        fig = h.fig;
        return
    end
    if ~isempty(h) && isgraphics(h.fig), delete(h.fig); end
    h = build(hubs, spin, max_rpm);
    warm = zeros(21, 1); warm(5) = 1;   % a first drawing before the run: the first one costs 2 s (graphics start-up), which a paced run cannot take back
    draw(h, warm); drawnow;
    fig = h.fig;
end

function h = build(hubs, spin, max_rpm)
    navy = [0.97 0.97 0.98]; panel = [1 1 1]; white = [0.24 0.29 0.35];   % paper, plot area, ink
    h.armed = false; h.clock = []; h.t0 = 0; h.last = []; h.drawn = -Inf;   % viz.liveView("start") arms the throttle
    h.hubs = hubs; h.trail = zeros(0, 3); h.time = zeros(1, 0); h.height = zeros(0, 2);
    h.fig = figure("Name", "Flight view", "NumberTitle", "off", "Color", navy, "MenuBar", "none", "ToolBar", "none", ...
        "Position", [80 80 1200 680], "InvertHardcopy", "off");
    % 3D scene, NED axes with Down pointing down
    ax = axes(h.fig, "Position", [0.03 0.06 0.60 0.86], "Color", [1 1 1], "YDir", "reverse", "ZDir", "reverse", ...
        "XColor", white, "YColor", white, "ZColor", white, "GridColor", [0.3 0.4 0.5], "FontSize", 10, "Projection", "perspective");
    hold(ax, "on"); grid(ax, "on"); axis(ax, "equal"); view(ax, -52, 20);
    xlim(ax, [-1.4 3.6]); ylim(ax, [-1.8 1.8]); zlim(ax, [-4 0.12]);
    xlabel(ax, "North (m)"); ylabel(ax, "East (m)"); zlabel(ax, "Down (m)");
    [gx, gy] = meshgrid(-1.4:0.5:3.6, -1.8:0.45:1.8);
    surf(ax, gx, gy, 0.1 * ones(size(gx)), "FaceColor", [0.90 0.92 0.89], "EdgeColor", [0.82 0.85 0.81]);
    t = linspace(0, 2 * pi, 40);
    patch(ax, 0.35 * cos(t), 0.35 * sin(t), 0.095 * ones(size(t)), [0.95 0.95 0.95], "EdgeColor", [0.9 0.5 0.2], "LineWidth", 2);
    text(ax, 0, 0, 0.09, "H", "HorizontalAlignment", "center", "FontWeight", "bold", "Color", [0.9 0.5 0.2]);
    h.path = plot3(ax, NaN, NaN, NaN, "-", "Color", [0.18 0.45 0.75], "LineWidth", 2);
    h.target = plot3(ax, NaN, NaN, NaN, "o", "Color", [0.91 0.4 0.1], "MarkerSize", 13, "LineWidth", 2);
    h.shadow = patch(ax, NaN, NaN, NaN, [0.2 0.3 0.2], "EdgeColor", "none", "FaceAlpha", 0.3);
    h.body = hgtransform(ax);
    r = 0.14; circle = [r * cos(t); r * sin(t); zeros(size(t))];
    [cx, cy, cz] = cylinder(1, 16);
    for i = 1:size(hubs, 2)
        c = hubs(:, i);
        color = [0.24 0.29 0.36];
        if c(1) > 0, color = [0.91 0.51 0.23]; end   % front motors
        plot3([0 c(1)], [0 c(2)], [0 0], "-", "Parent", h.body, "Color", [0.24 0.29 0.36], "LineWidth", 5);
        surf(0.02 * cx + c(1), 0.02 * cy + c(2), (c(3) - 0.005) * cz, "Parent", h.body, "FaceColor", color, "EdgeColor", "none");
        patch(circle(1, :) + c(1), circle(2, :) + c(2), circle(3, :) + c(3), [0.35 0.6 0.85], "Parent", h.body, ...
            "FaceAlpha", 0.35, "EdgeColor", [0.18 0.45 0.75]);
        h.blade(i) = plot3([0 0], [0 0], [0 0], "-", "Parent", h.body, "Color", [0.12 0.15 0.2], "LineWidth", 3);
    end
    v = [0.085 0.05; 0.05 0.085; -0.05 0.085; -0.085 0.05; -0.085 -0.05; -0.05 -0.085; 0.05 -0.085; 0.085 -0.05];
    for z = [-0.02 0.015], patch(v(:, 1), v(:, 2), z * ones(8, 1), [0.2 0.25 0.32], "Parent", h.body); end
    for s = [-1 1]
        for x = [-0.05 0.05], plot3([x 1.3 * x], s * [0.06 0.13], [0 0.15], "Parent", h.body, "Color", [0.24 0.29 0.36], "LineWidth", 3); end
        plot3([-0.12 0.12], s * [0.13 0.13], [0.15 0.15], "Parent", h.body, "Color", [0.2 0.25 0.32], "LineWidth", 4);
    end
    h.spin = spin;
    h.title = annotation(h.fig, "textbox", [0.03 0.925 0.6 0.06], "String", "", "EdgeColor", "none", "Color", white, "FontSize", 15, ...
        "FontWeight", "bold", "VerticalAlignment", "middle");
    % artificial horizon
    at = axes(h.fig, "Position", [0.665 0.52 0.20 0.40], "Color", panel); axis(at, "equal", "off"); hold(at, "on");
    xlim(at, [-1.1 1.1]); ylim(at, [-1.1 1.1]);
    h.sky = patch(at, cos(t), sin(t), [0.72 0.84 0.94], "EdgeColor", "none");
    h.earth = patch(at, NaN, NaN, [0.80 0.72 0.62], "EdgeColor", "none");
    h.ladder = plot(at, NaN, NaN, "-", "Color", "w", "LineWidth", 1.5);
    plot(at, cos(t), sin(t), "-", "Color", white, "LineWidth", 3);
    plot(at, [-0.5 -0.18 -0.18 NaN 0.18 0.18 0.5], [0 0 -0.08 NaN -0.08 0 0], "-", "Color", [0.91 0.4 0.1], "LineWidth", 4);
    plot(at, 0, 0, ".", "Color", [0.91 0.4 0.1], "MarkerSize", 16);
    h.numbers = annotation(h.fig, "textbox", [0.87 0.52 0.125 0.40], "String", "", "EdgeColor", "none", "Color", white, ...
        "FontSize", 13, "VerticalAlignment", "middle", "FontName", "Arial");
    % height over time and motors
    h.strip = axes(h.fig, "Position", [0.70 0.30 0.27 0.17], "Color", panel, "XColor", white, "YColor", white, "GridColor", [0.5 0.55 0.6]);
    hold(h.strip, "on"); grid(h.strip, "on"); title(h.strip, "Height and target", "Color", white, "FontWeight", "normal"); ylabel(h.strip, "m");
    h.targetLine = plot(h.strip, NaN, NaN, "--", "Color", [0.95 0.6 0.3], "LineWidth", 1.5);
    h.heightLine = plot(h.strip, NaN, NaN, "-", "Color", [0.18 0.45 0.75], "LineWidth", 2);
    am = axes(h.fig, "Position", [0.70 0.06 0.27 0.15], "Color", panel, "XColor", white, "YColor", white);
    h.motors = barh(am, 1:size(hubs, 2), zeros(1, size(hubs, 2)), 0.6, "FaceColor", [0.18 0.45 0.75], "EdgeColor", "none");
    set(am, "YDir", "reverse", "Color", panel, "XColor", white, "YColor", white); xlim(am, [0 1000 * ceil(frames.rpmToKrpm(1.03 * max_rpm))]); xline(am, max_rpm, "Color", [0.84 0.38 0.33], "LineWidth", 2); xlabel(am, "rpm"); title(am, "Motor speed, red line: maximum", "Color", white, "FontWeight", "normal");
end

function draw(h, view)
    p = view(2:4); q = view(5:8); target = view(9:11); speed = view(12:15);
    R = eye(3);
    if all(isfinite(q)), R = frames.quatToDcm(q); end
    h.body.Matrix = [R, p; 0 0 0 1];
    set(h.target, "XData", target(1), "YData", target(2), "ZData", target(3));
    axis_ = ancestor(h.path, "axes"); far = 0.4;   % the scene grows when a slider moves the target out of it
    for i = 1:3
        name = "XYZ"; name = extractBetween(name, i, i) + "Lim"; old = axis_.(name);
        new = [min([old(1); p(i) - far; target(i) - far]), max([old(2); p(i) + far * (i < 3); target(i) + far * (i < 3)])];
        if ~isequal(new, old) && all(isfinite(new)), axis_.(name) = new; end
    end
    t = linspace(0, 2 * pi, 30); size_m = 0.28;
    set(h.shadow, "XData", p(1) + size_m * cos(t), "YData", p(2) + size_m * sin(t), "ZData", 0.09 * ones(size(t)));
    for i = 1:numel(h.blade)
        angle = 0;
        if speed(i) > 1, angle = mod(-h.spin(i) * 7 * view(1) * (1 + 0.1 * i), 2 * pi); end   % slowed down for the eye
        d = 0.135 * [cos(angle); sin(angle)]; c = h.hubs(:, i);
        set(h.blade(i), "XData", c(1) + [-d(1) d(1)], "YData", c(2) + [-d(2) d(2)], "ZData", c(3) * [1 1]);
    end
    % horizon: nose up moves it down, right roll turns it counterclockwise (its right end goes up)
    roll = frames.degToRad(view(19)); pitch = view(20) / 45;
    pitch = max(-0.95, min(0.95, pitch));
    a = linspace(pi - asin(-pitch), 2 * pi + asin(-pitch), 40);
    turn = [cos(roll) -sin(roll); sin(roll) cos(roll)];
    e = turn * [cos(a); sin(a)];
    set(h.earth, "XData", e(1, :), "YData", e(2, :));
    lines = [];
    for step = [-20 -10 0 10 20]
        y = step / 45 - pitch; w = 0.16;
        if step == 0, w = sqrt(max(0, 1 - y ^ 2)); end
        if abs(y) < 0.9, lines = [lines, turn * [-w w; y y], [NaN; NaN]]; end %#ok<AGROW>
    end
    if ~isempty(lines), set(h.ladder, "XData", lines(1, :), "YData", lines(2, :)); end
    set(h.motors, "YData", frames.radPerSecToRpm(speed(1:numel(h.blade))));
    names = ["Uninitialized", "Disarmed", "Spool-up", "Ready for takeoff", "Ramp-up", "In flight"];
    h.title.String = sprintf("%s      t = %.1f s", names(min(max(view(16), 0), 5) + 1), view(1));
    h.numbers.String = sprintf("Height %5.2f m\nClimb  %+5.2f m/s\n\nRoll  %+6.1f°\nPitch %+6.1f°\nYaw   %+6.1f°\n\nBus   %5.1f V", ...
        -p(3), view(18), view(19), view(20), view(21), view(17));
end
