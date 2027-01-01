function fig = vehicle_panel(m, d)
%VEHICLE_PANEL Panel to set up the vehicle before a flight, without editing files (issue #355).
%   fig = vehicle_panel(m, d) opens the window for the open model m (default bdroot, else models/uav_first_flight.slx is loaded).
%   Values, units, limits and sources come from tools/vehicle_description.m; the thrust-to-weight ratio, the hover thrust, the hover
%   speed and the suggested MC_YAWRATE_K are computed from the entered values (tools/vehicle_derived.m). "Apply to the model" calls
%   tools/vehicle_apply.m; configurations are saved and loaded with tools/vehicle_sets.m. What the controller does not follow by itself
%   is written beside the computed values. Applying during a run is refused.
    root = string(fileparts(fileparts(mfilename("fullpath"))));
    addpath(fullfile(root, "src"), genpath(fullfile(root, "config")));   % the project path holds only its root (#395)
    if nargin < 1 || isempty(m) || string(m) == "", m = bdroot; end
    if nargin < 2 || isempty(d), d = vehicle_description(); end
    m = string(m);
    delete(findall(groot, "Type", "figure", "Tag", "vehicle"));
    paper = [0.965 0.97 0.976]; navy = [0.12 0.23 0.37]; blue = [0.18 0.5 0.76]; muted = [0.35 0.41 0.47]; errCol = [0.75 0.2 0.15];
    changedCol = [1 0.96 0.82];
    mono = get(groot, "FixedWidthFontName");
    names = reshape(string(d.table.name), 1, []);
    cur = d.defaults; fields = struct();
    applied = vehicle_state(m);   % what the next Run flies: the configuration of the model, or [] for the files of config/
    startName = "";
    if ~isempty(applied)
        for n = string(fieldnames(applied.values))', if isfield(cur, n), cur.(n) = applied.values.(n); end, end
        startName = string(applied.name);
    end
    fig = uifigure("Name", "Vehicle configuration", "Position", [40 40 1180 700], "Theme", "light", "Tag", "vehicle", ...
        "Color", paper, "Resize", "on");
    root = uigridlayout(fig, [4, 1], "RowHeight", {36, "1x", 62, 24}, "ColumnWidth", {"1x"}, "RowSpacing", 10, ...
        "Padding", [16 10 16 12], "BackgroundColor", paper);
    top = place(uigridlayout(root, [1, 7], "ColumnWidth", {"fit", 250, 170, "fit", "fit", "1x", "fit"}, "RowHeight", {"1x"}, ...
        "ColumnSpacing", 8, "Padding", [0 0 0 0], "BackgroundColor", paper), 1, 1);
    place(uilabel(top, "Text", "Configuration", "FontWeight", "bold", "FontColor", navy), 1, 1);
    setDrop = place(uidropdown(top, "Items", setItems(), "Tag", "set", "ValueChangedFcn", @(~, ~) onSet()), 1, 2);
    nameField = place(uieditfield(top, "text", "Tag", "label", "Placeholder", "Name to save"), 1, 3);
    place(uibutton(top, "Text", "Save", "Tag", "save", "ButtonPushedFcn", @(~, ~) onSave()), 1, 4);
    place(uibutton(top, "Text", "Defaults", "Tag", "defaults", "ButtonPushedFcn", @(~, ~) applySet(d.defaults, string(d.sets(1).label))), 1, 5);
    countLbl = place(uilabel(top, "Text", "", "Tag", "count", "HorizontalAlignment", "right", "FontColor", muted), 1, 7);

    main = place(uigridlayout(root, [1, 2], "ColumnWidth", {"1.7x", "1x"}, "RowHeight", {"1x"}, "ColumnSpacing", 14, ...
        "Padding", [0 0 0 0], "BackgroundColor", paper), 2, 1);
    card = place(uipanel(main, "BackgroundColor", "w"), 1, 1);
    groups = reshape(unique(string(d.table.group), "stable"), 1, []);
    nRows = 1; heights = {24};
    for g = groups
        heights{end + 1} = 28; nRows = nRows + 1;                                    %#ok<AGROW>
        for i = reshape(find(string(d.table.group) == g), 1, [])
            nRows = nRows + 1; heights{end + 1} = 30;                                %#ok<AGROW>
            if names(i) == "tilt_deg", nRows = nRows + 1; heights{end + 1} = 30; end %#ok<AGROW>
        end
    end
    tg = uigridlayout(card, [nRows, 5], "ColumnWidth", {185, 120, 100, 90, "1x"}, "RowHeight", heights, "RowSpacing", 4, ...
        "ColumnSpacing", 8, "Padding", [14 10 14 8], "Scrollable", "on", "BackgroundColor", "w");
    heads = ["Name", "Value", "Unit", "Default", "Note"]; aligns = ["left", "right", "left", "right", "left"];
    for c = 1:5
        place(uilabel(tg, "Text", heads(c), "FontWeight", "bold", "FontColor", muted, ...
            "HorizontalAlignment", aligns(c)), 1, c);
    end
    r = 1; tiltFields = gobjects(1, 4); tiltBox = []; modeDrop = [];
    for g = groups
        r = r + 1;
        place(uilabel(tg, "Text", g, "FontWeight", "bold", "FontColor", navy), r, [1 5]);
        for i = reshape(find(string(d.table.group) == g), 1, [])
            r = r + 1; name = names(i); row = d.table(i, :); def = d.defaults.(name);
            place(uilabel(tg, "Text", string(row.label), "Tooltip", "Default from " + string(row.source) + "; limits " + ...
                sprintf("%.5g to %.5g", row.min, row.max) + " " + string(row.unit)), r, 1);
            place(uilabel(tg, "Text", prettyUnit(string(row.unit)), "FontColor", muted), r, 3);
            place(uilabel(tg, "Text", string(row.note), "FontColor", muted, "FontSize", 11), r, 5);
            if name == "tilt_deg"
                modeDrop = place(uidropdown(tg, "Items", ["One angle", "Each motor"], "Tag", "tilt_mode", ...
                    "ValueChangedFcn", @(~, ~) onTiltMode()), r, 2);
                place(uilabel(tg, "Text", sprintf("%.5g", def(1)), "HorizontalAlignment", "right", "FontColor", muted), r, 4);
                r = r + 1;
                tiltBox = place(uigridlayout(tg, [1, 5], "ColumnWidth", {"fit", "1x", "1x", "1x", "1x"}, "ColumnSpacing", 6, ...
                    "Padding", [0 0 0 0], "BackgroundColor", "w"), r, [2 5]);
                place(uilabel(tiltBox, "Text", "Motor 1 to 4", "FontColor", muted), 1, 1);
                for q = 1:4
                    tiltFields(q) = place(uieditfield(tiltBox, "numeric", "Value", cur.tilt_deg(q), "Limits", [row.min row.max], ...
                        "ValueDisplayFormat", "%.5g", "Tag", "field_tilt_" + q, "ValueChangedFcn", @(~, ~) onTilt()), 1, q + 1);
                end
            elseif row.locked
                fields.(name) = place(uilabel(tg, "Text", sprintf("%.5g", def), "HorizontalAlignment", "right", "FontColor", muted, ...
                    "Tag", "field_" + name), r, 2);
                place(uilabel(tg, "Text", sprintf("%.5g", def), "HorizontalAlignment", "right", "FontColor", muted), r, 4);
            else
                fields.(name) = place(uieditfield(tg, "numeric", "Value", cur.(name), "Limits", [row.min row.max], ...
                    "ValueDisplayFormat", "%.5g", "Tag", "field_" + name, "ValueChangedFcn", @(f, ~) onEdit(name, f.Value)), r, 2);
                place(uilabel(tg, "Text", sprintf("%.5g", def), "HorizontalAlignment", "right", "FontColor", muted), r, 4);
            end
        end
    end

    side = place(uipanel(main, "BackgroundColor", "w"), 1, 2);
    sg = uigridlayout(side, [11, 2], "ColumnWidth", {"1x", 120}, ...
        "RowHeight", {26, 26, 26, 26, 26, 14, 24, 26, 26, "1x", 40}, "RowSpacing", 6, "Padding", [16 12 16 12], "BackgroundColor", "w");
    place(uilabel(sg, "Text", "Computed from the values", "FontWeight", "bold", "FontColor", navy), 1, [1 2]);
    labels = ["Thrust-to-weight ratio", "Hover thrust (share of full thrust)", "Hover rotor speed", "MC_YAWRATE_K factor for this tilt"];
    derived = gobjects(1, 4);
    for q = 1:4
        place(uilabel(sg, "Text", labels(q)), q + 1, 1);
        derived(q) = place(uilabel(sg, "Text", "", "HorizontalAlignment", "right", "FontName", mono, "Tag", "derived_" + q), q + 1, 2);
    end
    place(uilabel(sg, "Text", "Apply options", "FontWeight", "bold", "FontColor", navy), 7, [1 2]);
    followBox = place(uicheckbox(sg, "Text", "Update the controller (hover thrust follows)", "Tag", "follow", "Value", ~isempty(applied) && applied.follow, "ValueChangedFcn", @(~, ~) refreshAll()), 8, [1 2]);
    yawApply = place(uicheckbox(sg, "Text", "Also apply the yaw gain for the tilt", "Tag", "apply_yaw", "Value", ~isempty(applied) && applied.apply_yaw, "ValueChangedFcn", @(~, ~) refreshAll()), 9, [1 2]);
    errLbl = place(uilabel(sg, "Text", "", "Tag", "problems", "FontColor", errCol, "WordWrap", "on", "VerticalAlignment", "bottom"), 10, [1 2]);
    applyBtn = place(uibutton(sg, "Text", "Apply to the model", "Tag", "apply", "BackgroundColor", blue, "FontColor", "w", ...
        "FontWeight", "bold", "ButtonPushedFcn", @(~, ~) onApply()), 11, [1 2]);
    stateLbl = place(uilabel(root, "Text", "", "Tag", "state", "FontColor", navy, "WordWrap", "on", "VerticalAlignment", "top", ...
        "BackgroundColor", "w"), 3, 1);
    statusLbl = place(uilabel(root, "Text", "", "Tag", "status", "FontColor", muted), 4, 1);
    defaultStatus = "Applying changes the vehicle of the open model only, not the files in config/. Not during a run.";
    if startName ~= "" && any(items0() == startName), setDrop.Value = startName; elseif ~isempty(applied), setDrop.Value = "Own values"; end
    if numel(unique(cur.tilt_deg)) > 1, modeDrop.Value = "Each motor"; end
    onTiltMode(); refreshAll();

    function items = items0()
        items = string(setDrop.Items);
    end
    function items = setItems()
        items = [string({d.sets.label}), vehicle_sets(d, "list"), "Own values"];
    end
    function onEdit(name, val)
        cur.(name) = val; markOwn(); refreshAll();
    end
    function onTilt()
        if string(modeDrop.Value) == "One angle", [tiltFields.Value] = deal(tiltFields(1).Value); end
        cur.tilt_deg = [tiltFields.Value]; markOwn(); refreshAll();
    end
    function onTiltMode()
        each = string(modeDrop.Value) == "Each motor";
        for q = 2:4, tiltFields(q).Visible = each; end
        if ~each, [tiltFields.Value] = deal(tiltFields(1).Value); cur.tilt_deg = [tiltFields.Value]; end
        refreshAll();
    end
    function markOwn()
        setDrop.Value = "Own values";
    end
    function onSet()
        chosen = string(setDrop.Value);
        if chosen == "Own values", return, end
        try
            idx = find(string({d.sets.label}) == chosen, 1);
            if ~isempty(idx), v = setValues(idx); else, v = vehicle_sets(d, "load", chosen); end
            applySet(v, chosen);
        catch cause
            setStatus(cause.message, true);
        end
    end
    function v = setValues(idx)
        v = d.defaults;
        for n = string(fieldnames(d.sets(idx).changes))', v.(n) = d.sets(idx).changes.(n); end
    end
    function applySet(v, label)
        cur = v;
        for n = names(names ~= "tilt_deg" & ~d.table.locked'), fields.(n).Value = v.(n); end
        for q = 1:4, tiltFields(q).Value = v.tilt_deg(q); end
        modeDrop.Value = "One angle"; if numel(unique(v.tilt_deg)) > 1, modeDrop.Value = "Each motor"; end
        onTiltMode(); setDrop.Value = label; refreshAll();
    end
    function onSave()
        lbl = strip(string(nameField.Value));
        if any(lbl == [string({d.sets.label}), "Own values"]), setStatus("Choose another name.", true); return, end
        try
            vehicle_sets(d, "save", lbl, cur);
        catch cause
            setStatus(cause.message, true); return
        end
        setDrop.Items = setItems(); setDrop.Value = lbl; nameField.Value = "";
        setStatus("Saved configuration """ + lbl + """.", false);
    end
    function refreshAll()
        out = vehicle_derived(d, cur);
        derived(1).Text = sprintf("%.3g", out.thrust_to_weight);
        derived(2).Text = sprintf("%.3g", out.hover_thrust);
        derived(3).Text = sprintf("%.0f rad/s", out.hover_speed_rad_s);
        derived(4).Text = sprintf("x %.3g", out.yaw_gain_factor);
        n = 0;
        for k = names(names ~= "tilt_deg")
            same = cur.(k) == d.defaults.(k); n = n + double(~same);
            if isfield(fields, k) && isa(fields.(k), "matlab.ui.control.NumericEditField")
                fields.(k).BackgroundColor = [1 1 1] .* same + changedCol .* ~same;
            end
        end
        tiltSame = isequal(cur.tilt_deg, d.defaults.tilt_deg); n = n + double(~tiltSame);
        for q = 1:4, tiltFields(q).BackgroundColor = [1 1 1] .* tiltSame + changedCol .* ~tiltSame; end
        yawApply.Enable = onOff(any(cur.tilt_deg > 0));
        if ~any(cur.tilt_deg > 0), yawApply.Value = false; end
        countLbl.Text = string(n) + " changed from the defaults";
        showState();
        errLbl.Text = join([out.problems, out.notes], " ");
        errLbl.FontColor = errCol; if isempty(out.problems), errLbl.FontColor = muted; end   % notes alone are no error
        applyBtn.Enable = onOff(isempty(out.problems));
        if isempty(out.problems), setStatus(defaultStatus, false); else, setStatus("Fix the values marked above first.", true); end
    end
    function onApply()
        label = string(setDrop.Value);
        state = struct("name", label, "values", cur, "follow", followBox.Value, "apply_yaw", yawApply.Value);
        try
            vehicle_apply(m, state);
        catch cause
            setStatus(cause.message, true); return
        end
        showState();
        setStatus("Applied """ + label + """ to " + m + ". The next flight uses it; its name is in the log.", false);
    end
    function showState()
        % Three facts, kept apart: what the next Run flies, whether the panel differs from that, whether it is a saved set.
        applied = vehicle_state(m);   % read again: the model is the truth, not a copy made when the panel opened
        if isempty(applied)
            base = d.defaults; baseFollow = false; baseYaw = false;
            next = "Next Run: the vehicle of the files in config/ (nothing applied to the model).";
        else
            base = d.defaults;
            for n = string(fieldnames(applied.values))', if isfield(base, n), base.(n) = applied.values.(n); end, end
            baseFollow = applied.follow; baseYaw = applied.apply_yaw;
            next = "Next Run: """ + string(applied.name) + """, applied to the model (" + diffCount(base) + " changed from the defaults; mass " + ...
                sprintf("%.5g", base.mass_kg) + " kg).";
        end
        edits = sum(arrayfun(@(k) ~isequal(cur.(k), base.(k)), names)) ...
            + double(logical(followBox.Value) ~= baseFollow) + double(logical(yawApply.Value) ~= baseYaw);
        if edits == 0
            panelLine = "Panel: the same as the next Run, nothing to apply.";
        else
            panelLine = "Panel: " + edits + " change(s) not applied yet. Press ""Apply to the model"", or the next Run ignores them.";
        end
        if string(setDrop.Value) == "Own values"
            saved = "Saved: these values are not a saved configuration (type a name and press Save).";
        else
            saved = "Saved: the values of the configuration """ + string(setDrop.Value) + """.";
        end
        stateLbl.Text = join([next, panelLine, saved], newline);
    end
    function n = diffCount(v)
        n = sum(arrayfun(@(k) ~isequal(v.(k), d.defaults.(k)), names));
    end
    function setStatus(text, isError)
        statusLbl.Text = text;
        if isError, statusLbl.FontColor = errCol; else, statusLbl.FontColor = muted; end
    end
end

function s = onOff(flag)
    s = "off"; if flag, s = "on"; end
end

function t = prettyUnit(u)
    t = replace(replace(u, "kg m^2", "kg m" + char(178)), "N s^2/rad^2", "N s" + char(178) + "/rad" + char(178));
    t = replace(t, "A h", "Ah");
end

function h = place(h, row, column)
    h.Layout.Row = row;
    h.Layout.Column = column;
end
