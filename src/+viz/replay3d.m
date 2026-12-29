function [nFrames, written] = replay3d(log, pRotor, file, options)
%REPLAY3D 3D replay of a run_flight log: in real time in a window, or as an MP4 (ADR-0006 D64, issue #101).
%   viz.replay3d(log, pRotor, Visible = true) plays the flight in real time in one window and returns at once: a timer
%   draws, so MATLAB and Simulink answer meanwhile. A slow machine skips frames, the playback stays as long as the flight.
%   When MATLAB stands still for more than 1 s the replay waits: it goes on where it was, not at the end of the flight.
%   Closing the window ends it, the next replay replaces it. No file is written: written is "", nFrames is 0.
%   [nFrames, written] = viz.replay3d(log, pRotor, file) writes a video, which keeps MATLAB busy for about as long as the
%   flight. Both draw the frame from the rotor geometry (pRotor: config/vehicle
%   rotor_params, position_frd_m, spin_dir and, if there, axis_frd as a short line along the thrust), the NED axes (down drawn downward), the trail of the position
%   estimate, the position setpoint marker and a phase readout. The video goes through VideoWriter; its frame k shows the
%   simulation time (k - 1) / 30 s, taken as the nearest logged sample, so the video lasts as long as the flight:
%   nFrames = round(duration * 30) (at least 1; the first frame is the first logged time). Only decimation; no interpolation. Reads estimate and setpoint topics only.
%   VideoWriter has no MPEG-4 profile on Linux (R2025b): there the video is Motion JPEG AVI and the extension of file is
%   changed to .avi; written is the path of the file that was written.
%   Options: FrameRate (default 30), Visible (default false).
%   Error ids: viz:log (a required signal is missing), viz:rotor (pRotor has no hubs, or an axis_frd that is not 3x1).
    arguments
        log (1, 1) struct
        pRotor (1, :) struct
        file (1, 1) string = ""
        options.FrameRate (1, 1) double {mustBePositive} = 30
        options.Visible (1, 1) logical = false
    end
    if ~isfield(log, "signals")
        error("viz:log", "log.signals is missing.");
    end
    s = log.signals;
    for name = ["vehicle_local_position", "vehicle_attitude", "trajectory_setpoint", "takeoff_status"]
        if ~isfield(s, name)
            error("viz:log", "log.signals.%s is missing.", name);
        end
    end
    if isempty(pRotor) || ~all(isfield(pRotor, ["position_frd_m", "spin_dir"]))
        error("viz:rotor", "pRotor must be a struct array with position_frd_m and spin_dir.");
    end
    hubs = [pRotor.position_frd_m];       % 3 x n, body FRD, m
    spin = [pRotor.spin_dir].';
    thrustAxes = zeros(3, 0);
    if isfield(pRotor, "axis_frd")
        if ~all(cellfun(@(a) isequal(size(a), [3 1]), {pRotor.axis_frd}))
            error("viz:rotor", "axis_frd must be 3x1 for every rotor.");
        end
        thrustAxes = [pRotor.axis_frd];   % 3 x n, unit, body FRD
    end
    lpos = s.vehicle_local_position; att = s.vehicle_attitude;
    sp = s.trajectory_setpoint; phase = s.takeoff_status;
    tPos = seconds(lpos.Time); tAtt = seconds(att.Time);
    position = [lpos.x, lpos.y, lpos.z];
    quat = att.q;
    t0 = min(tPos(1), tAtt(1));
    duration = max(tPos(end), tAtt(end)) - t0;
    nFrames = max(1, round(duration * options.FrameRate));
    stride = max(1, floor(size(position, 1) / nFrames));   % the trail needs one point per frame, a flight logs 500 per second
    labels = ["uninitialized", "disarmed", "spoolup", "ready for takeoff", "rampup", "flight"];
    target = column(sp, "position");
    tSp = seconds(sp.Time); tPhase = seconds(phase.Time);
    phaseState = double(phase.takeoff_state);

    margin = 0.5;
    r = max(vecnorm(hubs, 2, 1));
    points = [position; target(all(isfinite(target), 2), :)];
    lo = min(points, [], 1) - r - margin;
    hi = max(points, [], 1) + r + margin;
    endReplays();   % one replay at a time
    fig = figure("Name", "3D replay", "NumberTitle", "off", "Visible", ternary(options.Visible, "on", "off"), "Color", "w", "Position", [100 100 960 720]);
    cleanup = onCleanup(@() closeUnlessPlaying(fig));   % also after an error below
    theme(fig, "light");   % black text on white, also when MATLAB is dark
    ax = axes(fig);
    hold(ax, "on"); grid(ax, "on"); axis(ax, "equal");
    xlim(ax, lo(1) + [0 max(hi(1) - lo(1), 1)]); ylim(ax, lo(2) + [0 max(hi(2) - lo(2), 1)]);
    zlim(ax, lo(3) + [0 max(hi(3) - lo(3), 1)]);
    set(ax, "YDir", "reverse", "ZDir", "reverse");   % North, East, Down stay right-handed with Down pointing down
    xlabel(ax, "North, m"); ylabel(ax, "East, m"); zlabel(ax, "Down, m");
    view(ax, -45, 25);
    trail = plot3(ax, NaN, NaN, NaN, "-", "Color", [0.3 0.3 0.9]);
    marker = plot3(ax, NaN, NaN, NaN, "rx", "MarkerSize", 12, "LineWidth", 2);
    arms = gobjects(1, size(hubs, 2));
    for k = 1:size(hubs, 2)
        arms(k) = plot3(ax, NaN, NaN, NaN, "-", "Color", "k", "LineWidth", 2);
    end
    axisLines = gobjects(1, size(thrustAxes, 2));
    for k = 1:size(thrustAxes, 2)
        axisLines(k) = plot3(ax, NaN, NaN, NaN, "-", "Color", [0.9 0.5 0.1], "LineWidth", 2, "Tag", "thrust_axis");
    end
    nRotor = size(hubs, 2);
    rotors = scatter3(ax, NaN(nRotor, 1), NaN(nRotor, 1), NaN(nRotor, 1), 60, spin, "filled");
    colormap(ax, [0.85 0.2 0.2; 0.2 0.5 0.85]); clim(ax, [-1 1]);
    nose = plot3(ax, NaN, NaN, NaN, "-", "Color", [0 0.6 0], "LineWidth", 3);
    readout = text(ax, 0.02, 0.95, "", "Units", "normalized", "FontSize", 12, "VerticalAlignment", "top");

    noseBody = [0.5 * max(vecnorm(hubs, 2, 1)); 0; 0];
    if file == ""
        nFrames = 0; written = "";
        play(fig, @show, t0, duration, 1 / options.FrameRate);
        return
    end

    folder = fileparts(file);
    if folder ~= "" && ~isfolder(folder), mkdir(folder); end
    profiles = string({VideoWriter.getProfiles().Name});
    if any(profiles == "MPEG-4")
        profile = "MPEG-4";
    else
        profile = "Motion JPEG AVI";
        [folder, name] = fileparts(file);
        file = fullfile(folder, name + ".avi");
    end
    written = file;
    writer = VideoWriter(file, profile);
    writer.FrameRate = options.FrameRate;
    open(writer);
    closer = onCleanup(@() close(writer));
    for k = 1:nFrames
        show(t0 + (k - 1) / options.FrameRate);
        drawnow;
        writeVideo(writer, getframe(fig));
    end
    clear closer

    function show(t)
        % Draw the flight at time t, s.
        iPos = nearest(tPos, t); iAtt = nearest(tAtt, t);
        c = position(iPos, :).';
        q = quat(iAtt, :).';
        world = NaN(3, size(hubs, 2)); tip = NaN(3, 1);
        if all(isfinite(q)) && all(isfinite(c))   % a gap in the log draws nothing
            for h = 1:size(hubs, 2)
                world(:, h) = c + frames.rotateBodyToWorld(q, hubs(:, h));
            end
            tip = c + frames.rotateBodyToWorld(q, noseBody);
        end
        for h = 1:size(hubs, 2)
            set(arms(h), "XData", [c(1) world(1, h)], "YData", [c(2) world(2, h)], "ZData", [c(3) world(3, h)]);
        end
        for h = 1:size(thrustAxes, 2)
            head = world(:, h);
            if all(isfinite(head)), head = head + frames.rotateBodyToWorld(q, 0.5 * r * thrustAxes(:, h)); end
            set(axisLines(h), "XData", [world(1, h) head(1)], "YData", [world(2, h) head(2)], "ZData", [world(3, h) head(3)]);
        end
        set(rotors, "XData", world(1, :), "YData", world(2, :), "ZData", world(3, :));
        set(nose, "XData", [c(1) tip(1)], "YData", [c(2) tip(2)], "ZData", [c(3) tip(3)]);
        path = position([1:stride:iPos - 1, iPos], :);
        set(trail, "XData", path(:, 1), "YData", path(:, 2), "ZData", path(:, 3));
        iSp = nearest(tSp, t);
        set(marker, "XData", target(iSp, 1), "YData", target(iSp, 2), "ZData", target(iSp, 3));
        state = phaseState(nearest(tPhase, t));
        set(readout, "String", sprintf("t = %.2f s   %s", t, labels(min(max(state, 0), numel(labels) - 1) + 1)));
    end
end

function play(fig, show, t0, duration, period)
    % Show the flight from t0 on by the clock. The pause between two frames is what keeps the other windows alive.
    % One frame moves the flight by 1 s at most: after a standstill (#259) it goes on where it was.
    longestStep = 1;
    clock = tic; last = 0; t = 0;
    player = timer("Name", "replay3d", "ExecutionMode", "fixedSpacing", "Period", max(round(period, 3), 0.001), "BusyMode", "drop", ...
        "TimerFcn", @step, "StopFcn", @ended);
    fig.DeleteFcn = @(~, ~) halt(player);
    try
        start(player);
    catch err
        delete(player);
        rethrow(err);
    end
    fig.Tag = "replay3d";

    function step(~, ~)
        if ~isgraphics(fig), halt(player); return, end   % closed while this call was waiting
        now_s = toc(clock);
        t = min(t + min(now_s - last, longestStep), duration);
        last = now_s;
        try
            show(t0 + t);   % no drawnow here: it would run other callbacks inside this one, and MATLAB draws by itself when it is free
        catch err
            halt(player);   % R2025b goes on calling a timer whose callback failed
            rethrow(err);
        end
        if t >= duration, halt(player); end
    end

    function ended(~, ~)
        % After the last frame, a closed window or an error in a frame: nothing stays behind but the window.
        if isgraphics(fig), fig.DeleteFcn = ""; end
        delete(player);
    end
end

function halt(player)
    if isvalid(player), stop(player); end   % its StopFcn deletes it
end

function endReplays()
    delete(findall(groot, "Type", "figure", "Tag", "replay3d"));
    for player = timerfindall("Name", "replay3d")   % none, unless its window went another way
        halt(player);
        delete(player);
    end
end

function closeUnlessPlaying(fig)
    if isgraphics(fig) && fig.Tag ~= "replay3d", close(fig); end
end

function i = nearest(t, tq)
    % Index of the logged sample nearest to tq (the first one on a tie); t is increasing.
    [~, i] = min(abs(t - tq));
end

function out = ternary(cond, a, b)
    if cond, out = a; else, out = b; end
end

function v = column(tt, name)
    if ismember(name, tt.Properties.VariableNames), v = tt.(name); else, v = tt.Data; end
end
