function canvas_values(m)
%CANVAS_VALUES Everything on the canvas of the model that shows a parameter: the scales of dials and charts, and the values in the
%   texts. A text with {name} keeps that template in its Tag. Runs as InitFcn of the model, so a change in the model workspace is on the canvas at the next start.
%   The start also sets what an endless flight logs (tools/log_window.m) and which sliders have a value to move (tools/bind_sliders.m).
    m = string(m); dirty = get_param(m, "Dirty");
    restore = onCleanup(@() set_param(m, "Dirty", dirty)); %#ok<NASGU>
    log_window(m);
    bind_sliders(m);
    w = get_param(m, "ModelWorkspace"); p = w.getVariable("p"); k = w.getVariable("k").Value;
    top = frames.radPerSecToRpm(p.propulsion.SIM_GZ_EC_MAX * max([p.rotor.omega_max_scale]));
    full = 1000 * ceil(frames.rpmToKrpm(1.03 * top));   % rounded up to the next 1000 rpm
    for i = 1:4, scale(m + "/monitor/motor_" + i, [0 full], 2000, [0.9 * top, top, 244, 190, 90; top, full, 214, 96, 84]); end
    v = p.battery_params.bus_voltage_v;
    if p.battery_params.level.battery ~= power.BatteryModel.idealSource, v = p.battery_params.cells_in_series * max(p.battery_params.ocv_cell_v); end
    volts = [floor(0.7 * v), ceil(1.2 * v)];
    scale(m + "/monitor/voltage", volts, 2, zeros(0, 5));
    if ~isfield(k, "flight_sequence"), offset = k.air.position_sp;   % a start in the air has setpoints
    elseif isfield(k.flight_sequence, "offset_m"), offset = k.flight_sequence.offset_m;
    else, offset = [k.flight_sequence.position_m, [20 -20; 20 -20; 0 0]];   % m, room for the segments without a position
    end
    height = max(2, ceil(1.6 * max(abs(offset(3, :)))));
    scale(m + "/monitor/height", [0 height], max(1, ceil(height / 6)), zeros(0, 5));
    heights(m + "/monitor/down_offset_m");
    range = @(x) [min([0, x]) - 1, max([0, x]) + 1];
    page = m + "/flight_analysis/chart_";
    motors = [compose("motor_%d_krpm", (1:4)'); "motor_krpm"];
    for motor = motors', set_param(page + motor, "YLimits", [0 frames.rpmToKrpm(full)]); end
    for c = {"voltage_v", volts; "up_m", [-0.5 height]; "north_m", range(offset(1, :)); "east_m", range(offset(2, :))}'
        set_param(page + c{1}, "YLimits", c{2});
    end
    for b = reshape(string(find_system(m, "SearchDepth", 2, "BlockType", "DashboardScope")), 1, []), set_param(b, "TimeSpan", string(p.n_steps * p.dt0)); end
    if p.battery_params.level.battery == power.BatteryModel.idealSource, pack = "constant source"; else, pack = p.battery_params.cells_in_series + " cells in series"; end
    steps = [p.dt0 p.dt1 p.dt2 p.dt3];
    values = dictionary(["dt", "hz"]' + (0:3), compose("%g", [1000 * steps; 1 ./ steps]));   % step in ms and rate in Hz of each group
    values("mass") = sprintf("%.2f", p.mass_properties.mass_kg); values("battery") = pack;
    % At the simplest level current and charge are constants, not results.
    off = ["Current", "Charge"]; off = off([p.propulsion.level.motor == propulsion.MotorModel.gzLag, p.battery_params.level.battery == power.BatteryModel.idealSource]);
    values("power_note") = " "; if ~isempty(off), values("power_note") = replace(join(off, " and "), "and C", "and c") + " not modelled at this level"; end
    values("rotors") = string(numel(p.rotor));
    for h = reshape(find_system(m, "FindAll", "on", "LookUnderMasks", "all", "MatchFilter", @Simulink.match.allVariants, "Type", "annotation"), 1, [])
        text = string(get_param(h, "Tag"));
        if ~contains(text, "{"), continue, end
        for name = keys(values)', text = replace(text, "{" + name + "}", values(name)); end
        a = get_param(h, "Object"); 
        if a.Interpreter == "rich", text = "<html><head></head><body>" + text + "</body></html>"; end
        a.Text = char(text);
    end
    [levels, flight] = settings_now(m);
    field = @(x, label, value) "color('gray'); text(" + x + ", 0.7, '" + label + "', 'horizontalAlignment', 'center');" + newline + ...
        "color('black'); text(" + x + ", 0.34, '" + value + "', 'horizontalAlignment', 'center');" + newline;
    display = "image('settings.svg', [0.4244 0.275 0.1513 0.45])" + newline + field(0.212, "Flight", flight) + field(0.788, "Model", settings_name(levels));
    if string(get_param(m + "/settings", "MaskDisplay")) ~= display, set_param(m + "/settings", "MaskDisplay", display); end
    flown_parameters(m);   % the analysis of this flight reads them
end

function scale(b, range, step, bands)
    limits = [range(1) step range(2)]; colors = struct("Min", {}, "Max", {}, "Color", {});
    for i = 1:size(bands, 1), colors(i) = struct("Min", bands(i, 1), "Max", bands(i, 2), "Color", bands(i, 3:5) / 255); end
    if isequal(reshape(get_param(b, "Limits"), 1, []), limits), return, end
    set_param(b, "Limits", limits);
    if ~isempty(colors), set_param(b, "ScaleColors", colors); end
end

function heights(b)
    % The slider moves an offset that counts down (NED); its face shows the height, one label per metre between its limits.
    limits = get_param(b, "Limits"); low = -limits(end); high = -limits(1); labels = "";
    for h = ceil(low):floor(high)
        labels = labels + sprintf('<text x="%.1f" y="80" font-family="Arial" font-size="17" text-anchor="middle" fill="#3d4a59">%d</text>', 33 + 317 * (h - low) / (high - low), h);
    end
    face = replace(string(fileread(fullfile(fileparts(fileparts(mfilename("fullpath"))), "models", "images", "face_bar.svg"))), "</svg>", labels + "</svg>");
    face = "data:image\/svg+xml;base64," + replace(string(matlab.net.base64encode(uint8(char(face)))), "/", "\/");
    c = string(get_param(b, "Configuration"));
    old = extractBetween(c, """BackgroundImageComponent"",""settings"":{""image"":{", "}");
    if contains(old(1), face), return, end
    set_param(b, "Configuration", replace(c, "{" + old(1) + "}", "{""size"":[380,101],""src"":""" + face + """}"));
end
