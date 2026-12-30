function fig = vehicle_panel(d)
%VEHICLE_PANEL Panel to set up the vehicle before a flight, without editing files (issue #355, rough first version).
%   fig = vehicle_panel() opens the window. Values, units, limits and sources come from tools/vehicle_description.m; the
%   thrust-to-weight ratio, the hover thrust, the hover speed and the suggested MC_YAWRATE_K are computed from the entered values
%   (tools/vehicle_derived.m). First version: the panel shows and checks values; applying them to the model is not wired yet.
    if nargin < 1, d = vehicle_description(); end
    delete(findall(groot, "Type", "figure", "Tag", "vehicle"));
    paper = [0.965 0.97 0.976]; navy = [0.12 0.23 0.37]; blue = [0.18 0.5 0.76]; muted = [0.35 0.41 0.47]; errCol = [0.75 0.2 0.15];
    mono = get(groot, "FixedWidthFontName");
    names = reshape(string(d.table.name), 1, []);
    cur = d.defaults; fields = struct(); rowOf = struct();
    fig = uifigure("Name", "Vehicle configuration", "Position", [40 40 1180 700], "Theme", "light", "Tag", "vehicle", ...
        "Color", paper, "Resize", "on");
    root = uigridlayout(fig, [3, 1], "RowHeight", {36, "1x", 28}, "ColumnWidth", {"1x"}, "RowSpacing", 10, ...
        "Padding", [16 10 16 12], "BackgroundColor", paper);
    top = place(uigridlayout(root, [1, 5], "ColumnWidth", {"fit", 260, "fit", "fit", "1x"}, "RowHeight", {"1x"}, ...
        "ColumnSpacing", 8, "Padding", [0 0 0 0], "BackgroundColor", paper), 1, 1);
    place(uilabel(top, "Text", "Configuration", "FontWeight", "bold", "FontColor", navy), 1, 1);
    setDrop = place(uidropdown(top, "Items", [string({d.sets.label}), "Own values"], "Tag", "set", ...
        "ValueChangedFcn", @(~, ~) onSet()), 1, 2);
    place(uibutton(top, "Text", "Defaults", "Tag", "defaults", "ButtonPushedFcn", @(~, ~) applySet(d.defaults, d.sets(1).label)), 1, 3);
    countLbl = place(uilabel(top, "Text", "", "Tag", "count", "HorizontalAlignment", "right", "FontColor", muted), 1, 5);

    main = place(uigridlayout(root, [1, 2], "ColumnWidth", {"1.7x", "1x"}, "RowHeight", {"1x"}, "ColumnSpacing", 14, ...
        "Padding", [0 0 0 0], "BackgroundColor", paper), 2, 1);
    card = place(uipanel(main, "BackgroundColor", "w"), 1, 1);
    groups = reshape(unique(string(d.table.group), "stable"), 1, []);
    nRows = 1; heights = {24};
    for g = groups
        heights{end + 1} = 28; nRows = nRows + 1;                                    %#ok<AGROW>
        for i = reshape(find(string(d.table.group) == g), 1, [])
            nRows = nRows + 1; heights{end + 1} = 30;                                %#ok<AGROW>
            if names(i) == "tilt_deg", nRows = nRows + 1; heights{end + 1} = 30; end %#ok<AGROW>   % the row of the mode
        end
    end
    tg = uigridlayout(card, [nRows, 5], "ColumnWidth", {185, 120, 95, 90, "1x"}, "RowHeight", heights, "RowSpacing", 4, ...
        "ColumnSpacing", 8, "Padding", [14 10 14 8], "Scrollable", "on", "BackgroundColor", "w");
    place(uilabel(tg, "Text", "Name", "FontWeight", "bold", "FontColor", muted), 1, 1);
    place(uilabel(tg, "Text", "Value", "FontWeight", "bold", "FontColor", muted, "HorizontalAlignment", "right"), 1, 2);
    place(uilabel(tg, "Text", "Unit", "FontWeight", "bold", "FontColor", muted), 1, 3);
    place(uilabel(tg, "Text", "Default", "FontWeight", "bold", "FontColor", muted, "HorizontalAlignment", "right"), 1, 4);
    place(uilabel(tg, "Text", "Source", "FontWeight", "bold", "FontColor", muted), 1, 5);
    r = 1; tiltFields = gobjects(1, 4); tiltBox = []; modeDrop = [];
    for g = groups
        r = r + 1;
        place(uilabel(tg, "Text", g, "FontWeight", "bold", "FontColor", navy), r, [1 5]);
        for i = reshape(find(string(d.table.group) == g), 1, [])
            r = r + 1; name = names(i); row = d.table(i, :); def = d.defaults.(name);
            place(uilabel(tg, "Text", string(row.label)), r, 1);
            place(uilabel(tg, "Text", string(row.unit), "FontColor", muted), r, 3);
            place(uilabel(tg, "Text", string(row.source), "FontColor", muted, "FontName", mono, "FontSize", 11), r, 5);
            if name == "tilt_deg"
                modeDrop = place(uidropdown(tg, "Items", ["One angle", "Each motor"], "Tag", "tilt_mode", ...
                    "ValueChangedFcn", @(~, ~) onTiltMode()), r, 2);
                place(uilabel(tg, "Text", sprintf("%.5g", def(1)), "HorizontalAlignment", "right", "FontColor", muted), r, 4);
                r = r + 1;
                tiltBox = place(uigridlayout(tg, [1, 4], "ColumnSpacing", 4, "Padding", [0 0 0 0], "BackgroundColor", "w"), r, [2 5]);
                for q = 1:4
                    tiltFields(q) = uieditfield(tiltBox, "numeric", "Value", cur.tilt_deg(q), "Limits", [row.min row.max], ...
                        "ValueDisplayFormat", "%.5g", "Tag", "field_tilt_" + q, "ValueChangedFcn", @(~, ~) onTilt());
                end
                rowOf.tilt_deg = r;
            else
                fields.(name) = place(uieditfield(tg, "numeric", "Value", def, "Limits", [row.min row.max], ...
                    "ValueDisplayFormat", "%.5g", "Tag", "field_" + name, "ValueChangedFcn", @(f, ~) onEdit(name, f.Value)), r, 2);
                place(uilabel(tg, "Text", sprintf("%.5g", def), "HorizontalAlignment", "right", "FontColor", muted), r, 4);
            end
        end
    end

    side = place(uipanel(main, "BackgroundColor", "w"), 1, 2);
    sg = uigridlayout(side, [9, 2], "ColumnWidth", {"1x", 110}, "RowHeight", {26, 28, 28, 28, 6, 28, 28, 28, 40}, ...
        "RowSpacing", 6, "Padding", [16 12 16 12], "BackgroundColor", "w");
    place(uilabel(sg, "Text", "Computed from the values", "FontWeight", "bold", "FontColor", navy), 1, [1 2]);
    labels = ["Thrust-to-weight ratio", "Hover thrust (share of full thrust)", "Hover rotor speed"];
    units = ["", "", "rad/s"];
    derived = gobjects(1, 3);
    for q = 1:3
        place(uilabel(sg, "Text", labels(q)), q + 1, 1);
        derived(q) = place(uilabel(sg, "Text", "", "HorizontalAlignment", "right", "FontName", mono, "Tag", "derived_" + q), q + 1, 2);
    end
    place(uilabel(sg, "Text", "Suggested MC_YAWRATE_K for this tilt"), 6, 1);
    yawLbl = place(uilabel(sg, "Text", "", "HorizontalAlignment", "right", "FontName", mono, "Tag", "yaw_gain"), 6, 2);
    yawApply = place(uicheckbox(sg, "Text", "Apply this gain with the vehicle", "Tag", "apply_yaw", "Value", false), 7, [1 2]);
    followBox = place(uicheckbox(sg, "Text", "Update the controller (hover thrust follows)", "Tag", "follow", "Value", false), 8, [1 2]);
    applyBtn = place(uibutton(sg, "Text", "Apply to the model", "Tag", "apply", "BackgroundColor", blue, "FontColor", "w", ...
        "FontWeight", "bold", "ButtonPushedFcn", @(~, ~) onApply()), 9, [1 2]);
    statusLbl = place(uilabel(root, "Text", "", "Tag", "status", "FontColor", muted), 3, 1);
    onTiltMode(); refreshAll();

    function onEdit(name, val)
        cur.(name) = val; markOwn(); refreshAll();
    end
    function onTilt()
        if string(modeDrop.Value) == "One angle", [tiltFields.Value] = deal(tiltFields(1).Value); end
        cur.tilt_deg = [tiltFields.Value]; markOwn(); refreshAll();
    end
    function onTiltMode()
        each = string(modeDrop.Value) == "Each motor";
        tiltBox.Visible = "on";
        for q = 2:4, tiltFields(q).Visible = each; end
        if ~each, cur.tilt_deg = repmat(tiltFields(1).Value, 1, 4); [tiltFields.Value] = deal(tiltFields(1).Value); end
        refreshAll();
    end
    function markOwn()
        setDrop.Value = "Own values";
    end
    function onSet()
        idx = find(string({d.sets.label}) == string(setDrop.Value), 1);
        if ~isempty(idx), applySet(setValues(idx), d.sets(idx).label); end
    end
    function v = setValues(idx)
        v = d.defaults;
        for n = string(fieldnames(d.sets(idx).changes))', v.(n) = d.sets(idx).changes.(n); end
    end
    function applySet(v, label)
        cur = v;
        for n = names(names ~= "tilt_deg"), fields.(n).Value = v.(n); end
        for q = 1:4, tiltFields(q).Value = v.tilt_deg(q); end
        modeDrop.Value = "One angle"; onTiltMode();
        setDrop.Value = label; refreshAll();
    end
    function refreshAll()
        out = vehicle_derived(d, cur);
        derived(1).Text = sprintf("%.3g", out.thrust_to_weight);
        derived(2).Text = sprintf("%.3g", out.hover_thrust);
        derived(3).Text = sprintf("%.0f", out.hover_speed_rad_s);
        yawLbl.Text = "x " + string(sprintf("%.3g", out.yaw_gain_factor));
        n = 0;
        for k = names(names ~= "tilt_deg"), n = n + double(cur.(k) ~= d.defaults.(k)); end
        n = n + double(~isequal(cur.tilt_deg, d.defaults.tilt_deg));
        countLbl.Text = string(n) + " changed from the defaults";
        if isempty(out.problems)
            statusLbl.Text = "Values are valid. Applying them changes the vehicle of the open model only, not the files in config/.";
            statusLbl.FontColor = muted; applyBtn.Enable = "on";
        else
            statusLbl.Text = join(out.problems, " "); statusLbl.FontColor = errCol; applyBtn.Enable = "off";
        end
    end
    function onApply()
        statusLbl.Text = "First version: applying to the model is not wired yet."; statusLbl.FontColor = muted;
    end
end

function h = place(h, row, column)
    h.Layout.Row = row;
    h.Layout.Column = column;
end
