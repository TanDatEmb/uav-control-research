function f = flightAnalysis(log, p, options)
%FLIGHTANALYSIS Every chart of a flight on tabs, and its main numbers.
%   f = viz.flightAnalysis(log, p, Visible = true) reads a run_flight log. The charts are those of PX4 Flight Review that this
%   model has signals for. Solid lines are estimates or measurements, dashed lines are setpoints. The grey band is the time
%   in flight. All time axes are linked: zoom in one chart moves all. Spectra use the time in flight. After the spectra come
%   a dark tab of spectrograms (power over time and frequency of the body rates and the torque commands, bright is strong, as in PX4
%   Flight Review) and a tab of the wind at the vehicle beside the position and attitude error. The last two tabs are
%   viz.controlQualityPages: the tracking of every loop, then the average step response of every loop.
%   Gains is a struct with IMU_GYRO_CUTOFF and IMU_DGYRO_CUTOFF (Hz): the spectrograms draw them as lines (none: no line).
%   The band of the controller is drawn from 0 to the crossover of the rate loop (eval.rateLoopMargins) when Gains is a whole gain set
%   (k.gains of the flight): it says "approximate" when the margins are, and nothing when the loop has no crossover or the vehicle cannot hover.
%   ControlBand is [low high] in Hz and replaces it on every axis (none: no guess from colour).
%   HoverThrust is the set value MPC_THR_HOVER of the flight, drawn beside the hover thrust estimate (NaN: no line).
%   It reads estimate, setpoint and actuator topics only, never a groundtruth topic (AGENTS.md rule 7).
    arguments
        log (1, 1) struct
        p (1, 1) struct
        options.Visible (1, 1) logical = false
        options.HoverThrust (1, 1) double = NaN
        options.Gains (1, 1) struct = struct()
        options.ControlBand (1, :) double = []
    end
    s = log.signals; d = viz.plotData(log);
    ink = [0.24 0.29 0.35]; color = [0.13 0.44 0.71; 0.90 0.49 0.13; 0.23 0.60 0.33; 0.58 0.40 0.70];
    f = figure("Name", "Flight analysis", "Color", [0.97 0.97 0.98], "Position", [40 40 1800 1000], "Visible", options.Visible, "NumberTitle", "off"); theme(f, "light");
    tabs = uitabgroup(f); grid4 = []; timed = gobjects(1, 0);
    phase = s.takeoff_status; t = seconds(phase.Time); flying = double(phase.takeoff_state) >= 5;
    span = [NaN NaN]; if any(flying), span = [t(find(flying, 1)), t(find(flying, 1, "last"))]; end
    pos = d(3).series; vel = d(4).series; att = d(1).series; rate = d(2).series;
    rotor = s.rotor_telemetry; time = seconds(rotor.Time); n = numel(p.rotor); motors = "motor " + (1:n);
    rpm = frames.radPerSecToRpm(rotor.rotor_speed_rad_s(:, 1:n)); limit = frames.radPerSecToRpm(p.propulsion.SIM_GZ_EC_MAX * max([p.rotor.omega_max_scale]));
    current = sum(rotor.battery_current_a(:, 1:n), 2); in = time >= span(1) & time <= span(2);

    page("Position");
    path = nexttile(grid4); hold(path, "on");
    plot(path, pos(4).y, pos(2).y, "--", "Color", ink); plot(path, pos(3).y, pos(1).y, "Color", color(1, :), "LineWidth", 1.3);
    title(path, "Path seen from above", "Color", ink); xlabel(path, "east (m)"); ylabel(path, "north (m)"); grid(path, "on"); axis(path, "equal"); dress(path);
    chart("North", "m", pos(1:2)); chart("East", "m", pos(3:4)); chart("Height", "m", flip_(pos(5:6)));
    a = chart("Flight phase", "", d(8).series); ylim(a, [-0.2 5.4]); yticks(a, 0:5); yticklabels(a, ["uninit" "disarmed" "spoolup" "ready" "rampup" "flight"]); chart("Velocity north", "m/s", vel(1:2)); chart("Velocity east", "m/s", vel(3:4)); chart("Velocity up", "m/s", flip_(vel(5:6)));

    page("Attitude and control", 3, 3);
    chart("Roll", "deg", att(1:2)); chart("Pitch", "deg", att(3:4)); chart("Yaw", "deg", att(5:6));
    chart("Roll rate", "deg/s", rate(1:2)); chart("Pitch rate", "deg/s", rate(3:4)); chart("Yaw rate", "deg/s", rate(5:6));
    chart("Thrust command", "1", solid(flip_(d(5).series(3)))); chart("Torque commands", "1", solid(d(6).series), ["roll", "pitch", "yaw"]);
    hoverChart(flip_(d(5).series(3)));

    page("Motors and power");
    a = chart("Motor speeds", "rpm", lines(rotor, rpm), motors);
    yline(a, limit, "--", "maximum " + round(limit), "LabelHorizontalAlignment", "left", "LabelVerticalAlignment", "bottom", "Color", [0.8 0.3 0.25], "HandleVisibility", "off");
    chart("Motor commands", "1", lines(s.actuator_motors, s.actuator_motors.control(:, 1:n)), motors);
    chart("Rotor thrust", "N", lines(rotor, rotor.rotor_thrust_n(:, 1:n)), motors);
    chart("Torque setpoint not reached", "", d(9).series);
    chart("Bus voltage", "V", lines(s.power_bus, s.power_bus.bus_voltage_v));
    drive = p.propulsion.level.motor ~= propulsion.MotorModel.gzLag;   % at the simplest level current and temperature are constants
    note(chart("Battery current", "A", lines(rotor, current)), drive);
    note(chart("Discharged", "mAh", lines(rotor, cumtrapz(time, current) / 3.6)), drive);
    note(chart("Winding temperature", "degC", lines(rotor, rotor.winding_temperature_degc(:, 1:n)), motors), max(rotor.winding_temperature_degc(:, 1)) > min(rotor.winding_temperature_degc(:, 1)));

    page("Vibration and spectra");
    accel = s.vehicle_acceleration; gyro = s.vehicle_angular_velocity; torque = s.torque_sp;
    chart("Acceleration", "m/s^2", lines(accel, accel.xyz), ["x", "y", "z"]);
    step = seconds(median(diff(accel.Time))); fast = accel.xyz - movmean(accel.xyz, max(3, round(0.1 / step)));
    chart("Vibration, fast part of the acceleration", "m/s^2 RMS", lines(accel, sqrt(movmean(sum(fast.^2, 2), max(3, round(0.5 / step))))));
    chart("Landed", "", lines(s.vehicle_land_detected, double(s.vehicle_land_detected.landed)));
    chart("Armed", "", lines(s.actuator_armed, double(s.actuator_armed.armed)));
    spectrum("Spectrum of the acceleration", "m/s^2", accel, accel.xyz, ["x", "y", "z"]);
    spectrum("Spectrum of the body rates", "deg/s", gyro, frames.radToDeg(gyro.xyz), ["roll", "pitch", "yaw"]);
    spectrum("Spectrum of the torque commands", "1", torque, torque.(torque.Properties.VariableNames{1}), ["roll", "pitch", "yaw"]);
    spectrum("Spectrum of the motor commands", "1", s.actuator_motors, s.actuator_motors.control(:, 1:n), motors);
    report = eval.controlQuality(log);
    margins = []; spectrograms(); windPage();
    viz.controlQualityPages(report, Parent = tabs);
    linkaxes(timed, "x"); xlim(timed(1), t([1 end]));   % an endless flight has a log of its last 10 minutes

    if ~drive, current(:) = NaN; end
    peak = NaN; if any(in), peak = max(current(in)); end   % a flight that never took off has none
    position = s.vehicle_local_position; target = s.trajectory_setpoint; clock = seconds(position.Time);
    want = interp1(seconds(target.Time), -target.position(:, 3), clock, "previous"); ok = isfinite(want) & clock >= span(1) & clock <= span(2);
    tilt = max(abs(frames.radToDeg(frames.quatToEuler(s.vehicle_attitude.q.'))), [], 2);   % of every sample: the curves keep one of several
    numbers = [ ...
        "Time in flight", sprintf("%.1f s", diff(span)); ...
        "Greatest height", sprintf("%.2f m", max(-position.z)); ...
        "Height error, RMS in flight", sprintf("%.3f m", rms(-position.z(ok) - want(ok))); ...
        "Greatest roll and pitch", sprintf("%.1f and %.1f deg", tilt(1), tilt(2)); ...
        "Fastest motor", sprintf("%.0f rpm, %.0f %% of maximum", max(rpm, [], "all"), 100 * max(rpm, [], "all") / limit); ...
        "Mean and peak current in flight", join(replace(string(compose("%.1f", [mean(current(in)), peak])), "NaN", "-"), " and ") + " A"; ...
        "Torque setpoint not reached", sprintf("%.2f %% of the time", 100 * mean(~s.torque_setpoint_achieved.Data))];
    numbers(:, 2) = replace(numbers(:, 2), "NaN", "-");   % a flight that never took off has none
    box = axes(uipanel(tabs.Children(1), "Units", "normalized", "Position", [0 0 1 0.12], "BorderType", "none", "BackgroundColor", f.Color), "Position", [0.02 0 0.97 1]);
    axis(box, "off"); xlim(box, [0 size(numbers, 1)]); ylim(box, [0 1]);
    for k = 1:size(numbers, 1)
        text(box, k - 1, 0.70, numbers(k, 1), "Color", ink, "FontSize", 9);
        text(box, k - 1, 0.36, numbers(k, 2), "Color", [0.12 0.23 0.37], "FontSize", 12, "FontWeight", "bold");
    end

    function spectrograms()
        % Dark tab: rows are body rate and torque command, columns the three axes. One colour scale per row: the top is the level that 0.1 % of the cells exceed, so a step does not hide the rest; 60 dB below it.
        dark = [0.08 0.09 0.12]; light = [0.88 0.9 0.93]; range = 60;
        tab = uitab(tabs, "Title", "Spectrograms", "BackgroundColor", dark);
        grid_ = tiledlayout(uipanel(tab, "Units", "normalized", "Position", [0 0 1 1], "BorderType", "none", "BackgroundColor", dark), 3, 3, "TileSpacing", "compact", "Padding", "compact");
        title(grid_, "Spectrograms: power over time and frequency", "FontSize", 16, "FontWeight", "bold", "Color", light);
        subtitle(grid_, "bright is strong, dB re unit^2/Hz, one scale per row. This simulation has no sensor noise or vibration: the lines show the vehicle's own motion only.", "Color", light);
        margins = rateMargins();
        g = s.vehicle_angular_velocity; tq = s.torque_sp; ac = s.vehicle_acceleration;
        rows = struct("tt", {g, tq, ac}, "y", {frames.radToDeg(g.xyz), tq.(tq.Properties.VariableNames{1}), ac.xyz}, "name", {"Body rate", "Torque command", "Acceleration"}, ...
            "unit", {"deg/s", "1", "m/s^2"}, "cutoff", {"IMU_GYRO_CUTOFF", "IMU_DGYRO_CUTOFF", ""}, "loop", {true, true, false}, ...
            "axis", {["roll", "pitch", "yaw"], ["roll", "pitch", "yaw"], ["x", "y", "z"]});
        for r = 1:3
            c = rows(r); [centre, hz, level] = viz.timeFrequency(seconds(c.tt.Time), c.y);
            shownRows = hz <= shown(hz(end)); seen = level(shownRows, :, :); seen = sort(seen(seen > -299));   % -300 dB: the floor of viz.timeFrequency
            top = 0; if ~isempty(seen), top = seen(max(1, ceil(0.999 * numel(seen)))); end
            for i = 1:3
                a = nexttile(grid_); timed(end + 1) = a; hold(a, "on"); %#ok<AGROW>
                set(a, "Color", dark, "XColor", light, "YColor", light, "GridColor", light, "FontSize", 9, "Box", "off", "YDir", "normal");
                if isempty(centre)
                    text(a, 0.5, 0.5, "log too short for a spectrogram", "Units", "normalized", "Color", light, "HorizontalAlignment", "center");
                else
                    imagesc(a, centre, hz, level(:, :, i)); set(a, "YDir", "normal"); colormap(a, parula); clim(a, top + [-range 0]);
                    cb = colorbar(a, "eastoutside"); cb.Color = light; cb.Label.String = "dB"; ylim(a, [0, shown(hz(end))]);
                    marks(a, c.cutoff, hz(end), light, i, c.loop);
                end
                title(a, c.name + ", " + c.axis(i) + " (" + c.unit + ")", "Color", light); xlabel(a, "s"); ylabel(a, "Hz");
            end
        end
    end
    function m = rateMargins()
        % The margins of the rate loop at hover with the gains of the flight; none without the gains or when the vehicle cannot hover.
        m = [];
        if ~isfield(options.Gains, "MC_ROLLRATE_P"), return, end
        try
            m = eval.rateLoopMargins(p, options.Gains);
        catch cause
            if ~ismember(string(cause.identifier), ["eval:hover", "eval:input"]), rethrow(cause); end
        end
    end
    function top = shown(nyquist)
        % The upper edge of the frequency axis: four times the highest filter cutoff, when the caller gives them, else half the sample rate.
        top = nyquist; given = [];
        for name = ["IMU_GYRO_CUTOFF", "IMU_DGYRO_CUTOFF"]
            if drawn(name, nyquist), given(end + 1) = options.Gains.(name); end %#ok<AGROW>
        end
        if ~isempty(given), top = min(nyquist, 4 * max(given)); end
    end
    function yes = drawn(name, nyquist)
        % A cutoff is drawn when it is given, above 0 (0 switches the filter off) and below the Nyquist frequency, and, for the gyro filter, when it is on.
        yes = isfield(options.Gains, name) && isscalar(options.Gains.(name)) && isfinite(options.Gains.(name)) && options.Gains.(name) > 0 ...
            && options.Gains.(name) < nyquist && (name ~= "IMU_GYRO_CUTOFF" || ~isfield(p, "gyro_filter_on") || p.gyro_filter_on);
    end
    function marks(a, cutoff, nyquist, light, axis_, loop)
        % The filter cutoff from the parameter, and the band of the controller: the one the caller gives, else from 0 to the crossover
        % of the rate loop of this axis (eval.rateLoopMargins), where the loop gain is above 1. No crossover, no band.
        if drawn(cutoff, nyquist)
            yline(a, options.Gains.(cutoff), "--", sprintf("%s %g Hz", cutoff, options.Gains.(cutoff)), "Color", light, "FontSize", 8, "Interpreter", "none", ...
                "LabelHorizontalAlignment", "left", "LabelVerticalAlignment", "bottom", "LineWidth", 1);
        end
        band = []; label = "control band";
        if loop, band = options.ControlBand; end
        if loop && isempty(band) && isstruct(margins) && isfinite(margins.crossover_hz(axis_))
            band = [0, margins.crossover_hz(axis_)];
            label = sprintf("control band, crossover %.1f Hz, phase margin %.0f deg", margins.crossover_hz(axis_), margins.phase_margin_deg(axis_));
            if ~margins.exact, label = label + " (approximate)"; end
        end
        if numel(band) == 2 && all(isfinite(band)) && band(1) < band(2) && band(1) < shown(nyquist)
            yregion(a, band(1), band(2), "FaceColor", "w", "FaceAlpha", 0.12, "HandleVisibility", "off");
            text(a, 0.99, min(band(2), shown(nyquist)) / shown(nyquist), label, "Units", "normalized", "Color", light, "FontSize", 8, "HorizontalAlignment", "right", "VerticalAlignment", "bottom");
        end
        if all(isfinite(span)), xline(a, span, ":", "Color", light, "HandleVisibility", "off"); end
    end
    function windPage()
        % Row 1 the wind at the vehicle (mean dashed). Row 2 the horizontal speed with what is left when the mean is taken away (turbulence and
        % gust), and the spectrum of that, with the band of the roll and pitch loops: energy below it is rejected, above it moves the vehicle.
        page("Wind", 2, 3);
        subtitle(grid4, "wind = estimated velocity minus the velocity relative to the air, NED; dashed: mean wind of the scenario", "Color", ink);
        [tw, wind] = viz.windAtVehicle(log); mean_ = zeros(3, 1); gust = NaN;
        if isfield(p, "environment")
            mean_ = p.environment.wind_ned_m_s; if any(p.environment.gust_ned_m_s), gust = p.environment.gust_start_s; end
        end
        if isfinite(gust), subtitle(grid4, grid4.Subtitle.String + ", orange line: the gust starts", "Color", ink); end
        names = ["north", "east", "down"]; none = isempty(tw);
        for i = 1:3
            a = chart("Wind " + names(i), "m/s", struct("name", "", "kind", {"estimate", "setpoint"}, "t_s", tw, "y", {wind(:, i), repmat(mean_(i), size(tw))}));
            if none, text(a, 0.5, 0.5, "no air velocity in this log", "Units", "normalized", "Color", ink, "HorizontalAlignment", "center"); end
            if isfinite(gust), xline(a, gust, "-", "gust", "Color", color(2, :), "FontSize", 8, "HandleVisibility", "off"); end
        end
        deviation = wind - mean_.';
        speed = struct("name", "", "kind", "estimate", "t_s", tw, "y", {vecnorm(wind(:, 1:2), 2, 2), vecnorm(deviation(:, 1:2), 2, 2)});
        a = chart("Horizontal wind: speed and deviation from the mean", "m/s", speed, ["speed", "deviation (turbulence, gust)"]);
        if none, text(a, 0.5, 0.5, "no air velocity in this log", "Units", "normalized", "Color", ink, "HorizontalAlignment", "center"); return, end
        if isfinite(gust), xline(a, gust, "-", "gust", "Color", color(2, :), "FontSize", 8, "HandleVisibility", "off"); end
        spectrum("Spectrum of the wind deviation", "m/s", timetable(seconds(tw), deviation), deviation, names);
        if isstruct(margins) && all(isfinite(margins.crossover_hz(1:2)))
            a = nexttile(grid4, 5); band = [min(margins.crossover_hz(1:2)), max(margins.crossover_hz(1:2))];
            xregion(a, 0, band(2), "FaceColor", color(2, :), "FaceAlpha", 0.10, "HandleVisibility", "off");
            text(a, 0.02, 0.06, sprintf("loops of roll and pitch act up to %.1f Hz", band(2)), "Units", "normalized", "Color", ink, "FontSize", 8);
        end
    end
    function page(name, rows, columns)
        if nargin < 2, rows = 2; columns = 4; end
        tab = uitab(tabs, "Title", name, "BackgroundColor", f.Color); low = 0; if name == "Position", low = 0.12; end
        grid4 = tiledlayout(uipanel(tab, "Units", "normalized", "Position", [0 low 1 1 - low], "BorderType", "none", "BackgroundColor", f.Color), rows, columns, "TileSpacing", "compact", "Padding", "compact");
        title(grid4, name, "FontSize", 16, "FontWeight", "bold", "Color", [0.12 0.23 0.37]);
        subtitle(grid4, "solid: estimate or measurement, dashed: setpoint, grey band: in flight", "Color", ink);
    end
    function a = chart(name, unit, list, names)
        a = nexttile(grid4); hold(a, "on"); m = 0; timed(end + 1) = a;
        if all(isfinite(span)), xregion(a, span(1), span(2), "FaceColor", [0.5 0.55 0.6], "FaceAlpha", 0.08, "HandleVisibility", "off"); end
        for q = list
            if q.kind == "setpoint", plot(a, q.t_s, q.y, "--", "Color", ink, "LineWidth", 1, "HandleVisibility", "off");
            else, m = m + 1; plot(a, q.t_s, q.y, "Color", color(mod(m - 1, 4) + 1, :), "LineWidth", 1.3); end
        end
        title(a, name, "Color", ink); xlabel(a, "s"); ylabel(a, unit); grid(a, "on"); dress(a);
        y = vertcat(list.y); y = y(isfinite(y)); least = 0.5;   % no zoom into rounding noise
        if contains(unit, "deg"), least = 5; elseif unit == "1" || unit == "", least = 0.1; end
        if ~isempty(y) && max(y) - min(y) < least, ylim(a, mean([min(y) max(y)]) + least * [-0.5 0.5]); end
        if nargin > 3, names_(a, names); end
        if isempty(y), text(a, 0.5, 0.5, "not modelled at this level", "Units", "normalized", "Color", ink, "HorizontalAlignment", "center"); end
    end
    function hoverChart(thrust)
        % The scale follows the estimate and the set value; the thrust command leaves the chart at take-off and landing.
        if ~isfield(s, "hover_thrust_estimate")
            a = chart("Hover thrust estimate", "1", lines(s.takeoff_status, nan(numel(t), 1)));
            set(findobj(a, "Type", "text"), "String", "not in this log"); return
        end
        tt = s.hover_thrust_estimate; h = double(tt.hover_thrust); h(tt.timestamp == 0) = NaN;   % 0 = nothing published yet
        drawn = lines(tt, h); h = drawn.y;   % what the chart shows, not every sample
        a = chart("Hover thrust estimate", "1", drawn);
        if ~any(isfinite(h)), set(findobj(a, "Type", "text"), "String", "no estimate in this flight"); end
        seen = [h(isfinite(h)); options.HoverThrust(isfinite(options.HoverThrust))];
        if ~isempty(seen), ylim(a, mean([min(seen) max(seen)]) + max(0.1, 1.3 * (max(seen) - min(seen))) * [-0.5 0.5]); end
        limits = ylim(a);
        plot(a, thrust.t_s, thrust.y, "--", "Color", [ink 0.5], "LineWidth", 0.8); ylim(a, limits);
        names_(a, ["estimate", "thrust command"]);
        if isfinite(options.HoverThrust), yline(a, options.HoverThrust, ":", "MPC_THR_HOVER", "Color", color(2, :), "LineWidth", 1.2, "FontSize", 8, "Interpreter", "none", "LabelHorizontalAlignment", "right", "LabelVerticalAlignment", "bottom", "HandleVisibility", "off"); end
        clock_ = seconds(tt.Time); from = clock_(diff([false; logical(tt.valid)]) == 1);   % each time it becomes valid
        for q = from.', xline(a, q, "-", "valid", "Color", color(3, :), "FontSize", 8, "LabelVerticalAlignment", "bottom", "LabelOrientation", "horizontal", "HandleVisibility", "off"); end
    end
    function spectrum(name, unit, tt, y, names)
        % Mean of windowed amplitude spectra (Hann, half overlap) over the time in flight.
        a = nexttile(grid4); hold(a, "on"); clock_ = seconds(tt.Time); y = y(clock_ >= span(1) & clock_ <= span(2), :);
        h = seconds(median(diff(tt.Time))); size_ = min(size(y, 1), 2048);
        if size_ >= 256
            w = 0.5 - 0.5 * cos(2 * pi * (0:size_ - 1).' / size_); sum_ = 0; count = 0;
            for from = 1:floor(size_ / 2):size(y, 1) - size_ + 1
                piece = y(from:from + size_ - 1, :); sum_ = sum_ + abs(fft((piece - mean(piece)) .* w)) * 2 / sum(w); count = count + 1;
            end
            pick = 2:floor(size_ / 2);
            for i = 1:size(y, 2), plot(a, (pick - 1) / (size_ * h), sum_(pick, i) / count, "Color", color(mod(i - 1, 4) + 1, :), "LineWidth", 1.1); end
            high = max(sum_(pick, :), [], "all") / count; set(a, "YScale", "log"); xlim(a, [0, 0.5 / h]);
            if high > 0, ylim(a, high * [1e-6 2]); end   % below that is rounding noise
        end
        title(a, name, "Color", ink); xlabel(a, "Hz"); ylabel(a, unit); grid(a, "on"); dress(a); names_(a, names);
    end
    function note(a, modelled)
        if ~modelled, text(a, 0.5, 0.6, "not modelled at this level", "Units", "normalized", "Color", ink, "HorizontalAlignment", "center"); end
    end
    function names_(a, names)
        v = ylim(a); if a.YScale == "log", v(2) = v(2) * 5; else, v(2) = v(2) + 0.18 * diff(v); end, ylim(a, v);   % room for the legend
        g = legend(a, names, "Location", "northeast", "Box", "off", "NumColumns", 4, "FontSize", 8, "TextColor", ink); g.ItemTokenSize = [12 8];
    end
    function dress(a)
        set(a, "Color", "w", "XColor", ink, "YColor", ink, "GridColor", ink, "GridAlpha", 0.12, "FontSize", 9, "Box", "off");
    end
    function list = lines(tt, y)
        clock_ = seconds(tt.Time); pick = 1:max(1, ceil(numel(clock_) / 4000)):numel(clock_); list = struct("name", {}, "kind", {}, "t_s", {}, "y", {});
        for i = 1:size(y, 2), list(i) = struct("name", "", "kind", "estimate", "t_s", clock_(pick), "y", y(pick, i)); end
    end
    function q = flip_(q)
        for i = 1:numel(q), q(i).y = -q(i).y; end
    end
    function q = solid(q)
        [q.kind] = deal("estimate");
    end
end
