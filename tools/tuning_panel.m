function fig = tuning_panel(m, d, fly)
%TUNING_PANEL Interactive panel to tune controller parameters on an open model and fly test steps (issue #356).
%   fig = tuning_panel(m, d) opens the tuning window for open model m (default bdroot) and controller description d
%   (default px4_tuning()). Parameter changes go into the model at once via tuning_apply; gain sets are saved and loaded
%   with tuning_sets; test steps and missions fly through tuning_step and tuning_fly. The code knows no parameter by name:
%   another controller only needs another description. A clock runs during a flight; MATLAB itself is busy then.
%   fly (optional): struct with the functions step and mission in place of tuning_step and tuning_fly, for tests.
    if nargin < 1 || isempty(m) || string(m) == "", m = bdroot; end
    if nargin < 2 || isempty(d), d = px4_tuning(); end
    if nargin < 3, fly = struct("step", @tuning_step, "mission", @tuning_fly); end
    m = string(m);

    delete(findall(groot, "Type", "figure", "Tag", "tuning"));   % one window at a time

    paper = [0.965 0.97 0.976]; navy = [0.12 0.23 0.37]; blue = [0.18 0.5 0.76]; muted = [0.35 0.41 0.47];
    errCol = [0.75 0.2 0.15]; orange = [0.85 0.47 0.02]; prevCol = [0.53 0.57 0.64];
    mono = get(groot, "FixedWidthFontName");
    defaultStatus = "A change acts at once, also during a flight. Rows that wait for the next flight say so.";

    names = reshape(string(d.table.name), 1, []);
    rowMap = struct();
    for i = 1:height(d.table), rowMap.(names(i)) = table2struct(d.table(i, :)); end
    def = pickTable(d.defaults);
    cur = pickTable(get_param(m, "ModelWorkspace").getVariable("k").Value.(d.place));
    undoStack = {}; lastStep = []; prevStep = []; lastLog = [];

    fig = uifigure("Name", d.name + " tuning", "Position", [40 40 1500 860], "Theme", "light", ...
        "Tag", "tuning", "Color", paper, "Resize", "on");
    root = uigridlayout(fig, [3, 1], "RowHeight", {36, "1x", 24}, "ColumnWidth", {"1x"}, ...
        "RowSpacing", 10, "Padding", [16 10 16 12], "BackgroundColor", paper);

    % Top row: gain sets, save, undo, defaults, and changed-value count.
    top = place(uigridlayout(root, [1, 7], "ColumnWidth", {"fit", 220, 140, "fit", "fit", "fit", "1x"}, ...
        "RowHeight", {"1x"}, "ColumnSpacing", 8, "Padding", [0 0 0 0], "BackgroundColor", paper), 1, 1);
    place(uilabel(top, "Text", "Gain set", "FontWeight", "bold", "FontColor", navy), 1, 1);
    setDrop = place(uidropdown(top, "Items", setItems(), "Value", matchSet(cur), "Tag", "set", ...
        "ValueChangedFcn", @(~, e) onSetChanged(e)), 1, 2);
    labelField = place(uieditfield(top, "text", "Tag", "label", "Placeholder", "Set name"), 1, 3);
    saveBtn = place(uibutton(top, "Text", "Save", "Tag", "save", "ButtonPushedFcn", @(~, ~) onSave()), 1, 4);
    undoBtn = place(uibutton(top, "Text", "Undo change", "Tag", "undo", "Enable", "off", ...
        "ButtonPushedFcn", @(~, ~) onUndo()), 1, 5);
    defaultsBtn = place(uibutton(top, "Text", "Defaults", "Tag", "defaults", ...
        "ButtonPushedFcn", @(~, ~) onDefaults()), 1, 6);
    countLbl = place(uilabel(top, "Text", "", "Tag", "count", "HorizontalAlignment", "right", "FontColor", muted), 1, 7);

    % Main area: parameter tabs on the left, test step and flight tools on the right.
    main = place(uigridlayout(root, [1, 2], "ColumnWidth", {"1x", "1.05x"}, "RowHeight", {"1x"}, ...
        "ColumnSpacing", 14, "Padding", [0 0 0 0], "BackgroundColor", paper), 2, 1);
    tabs = place(uitabgroup(main), 1, 1);
    fields = struct(); sliders = struct();
    for tabName = reshape(unique(string(d.table.tab), "stable"), 1, [])
        tab = uitab(tabs, "Title", tabName, "BackgroundColor", "w");
        tabIdx = find(string(d.table.tab) == tabName);
        groups = reshape(unique(string(d.table.group(tabIdx)), "stable"), 1, []);
        nRows = 1 + numel(groups) + numel(tabIdx);
        heights = cell(1, nRows); heights{1} = 24; r = 1;
        for g = groups
            r = r + 1; heights{r} = 28;
            nGroup = nnz(string(d.table.group(tabIdx)) == g);
            heights(r + 1:r + nGroup) = {32}; r = r + nGroup;
        end
        tg = uigridlayout(tab, [nRows, 5], "ColumnWidth", {165, "1x", 78, 125, 64}, "RowHeight", heights, ...
            "RowSpacing", 4, "ColumnSpacing", 8, "Padding", [12 10 12 8], "Scrollable", "on", "BackgroundColor", "w");
        place(uilabel(tg, "Text", "Parameter", "FontWeight", "bold", "FontColor", muted), 1, 1);
        place(uilabel(tg, "Text", "Value", "FontWeight", "bold", "FontColor", muted, "HorizontalAlignment", "right"), 1, 3);
        place(uilabel(tg, "Text", "Unit", "FontWeight", "bold", "FontColor", muted), 1, 4);
        place(uilabel(tg, "Text", "Default", "FontWeight", "bold", "FontColor", muted, "HorizontalAlignment", "right"), 1, 5);
        r = 1;
        for g = groups
            r = r + 1;
            place(uilabel(tg, "Text", g, "FontWeight", "bold", "FontColor", navy), r, [1 5]);
            for idx = reshape(tabIdx(string(d.table.group(tabIdx)) == g), 1, [])
                r = r + 1; name = names(idx); row = rowMap.(name);
                place(uilabel(tg, "Text", name, "FontName", mono), r, 1);
                lim = sliderLimits(row, def.(name), cur.(name));
                if isempty(lim)
                    sliders.(name) = [];
                else
                    sliders.(name) = place(uislider(tg, "Limits", lim, "Value", cur.(name), ...
                        "MajorTicks", [], "MinorTicks", [], "Tag", "slider_" + name, ...
                        "ValueChangedFcn", @(s, ~) onEdit(name, s.Value, true)), r, 2);
                end
                fields.(name) = place(uieditfield(tg, "numeric", "Value", cur.(name), ...
                    "Limits", [row.min row.max], "LowerLimitInclusive", "on", "UpperLimitInclusive", "on", ...
                    "ValueDisplayFormat", "%.5g", "Tag", "field_" + name, ...
                    "ValueChangedFcn", @(f, ~) onEdit(name, f.Value, false)), r, 3);
                unitText = string(row.unit);
                if string(row.acts) ~= "at once", unitText = unitText + " (" + string(row.acts) + ")"; end
                place(uilabel(tg, "Text", unitText, "FontColor", muted), r, 4);
                place(uilabel(tg, "Text", sprintf("%.5g", def.(name)), ...
                    "HorizontalAlignment", "right", "FontColor", muted), r, 5);
            end
        end
    end

    % Right panel: test step controls, response chart, step metrics, mission and control quality.
    rightCard = place(uipanel(main, "BackgroundColor", "w"), 1, 2);
    right = uigridlayout(rightCard, [4, 1], "RowHeight", {34, "1x", 92, 34}, "ColumnWidth", {"1x"}, ...
        "RowSpacing", 10, "Padding", [16 14 16 14], "BackgroundColor", "w");
    stepBar = place(uigridlayout(right, [1, 5], "ColumnWidth", {"fit", 115, 76, "1x", "fit"}, ...
        "RowHeight", {"1x"}, "ColumnSpacing", 8, "Padding", [0 0 0 0], "BackgroundColor", "w"), 1, 1);
    place(uilabel(stepBar, "Text", "Test step", "FontWeight", "bold", "FontColor", navy), 1, 1);
    stepLabels = string({d.steps.label});
    stepDrop = place(uidropdown(stepBar, "Items", stepLabels, "Value", stepLabels(1), "Tag", "step", ...
        "ValueChangedFcn", @(~, e) onStepChanged(e)), 1, 2);
    sizeField = place(uieditfield(stepBar, "numeric", "Value", d.steps(1).size, ...
        "Limits", [0 d.steps(1).max], "LowerLimitInclusive", "off", "UpperLimitInclusive", "on", ...
        "ValueDisplayFormat", "%.5g", "Tag", "size"), 1, 3);
    stepUnitLbl = place(uilabel(stepBar, "Text", string(d.steps(1).unit), "FontColor", muted), 1, 4);
    flyBtn = place(uibutton(stepBar, "Text", "Fly step", "Tag", "fly", "BackgroundColor", blue, ...
        "FontColor", "w", "FontWeight", "bold", "ButtonPushedFcn", @(~, ~) onFlyStep()), 1, 5);

    ax = place(uiaxes(right), 2, 1);
    ax.Color = "w"; ax.Box = "on"; grid(ax, "on");
    xlabel(ax, "time after the step (s)");
    ylabel(ax, stepLabels(1) + " (" + string(d.steps(1).unit) + ")");

    metricsTbl = place(uitable(right, "Data", cellstr(repmat("-", 2, 3)), ...
        "ColumnName", ["Rise time", "Overshoot", "Settling to 2 %"], ...
        "RowName", ["This flight", "Previous flight"], "ColumnEditable", false, ...
        "Tooltip", "Rise time, overshoot and settling are measured against the value at which the response settles.", ...
        "Tag", "metrics", "ColumnWidth", {'1x', '1x', '1x'}, "RowStriping", "off"), 3, 1);

    botBar = place(uigridlayout(right, [1, 4], "ColumnWidth", {220, "fit", "1x", "fit"}, ...
        "RowHeight", {"1x"}, "ColumnSpacing", 8, "Padding", [0 0 0 0], "BackgroundColor", "w"), 4, 1);
    missions = mission_names();
    missionDrop = place(uidropdown(botBar, "Items", missions, "Tag", "mission"), 1, 1);
    flyMissionBtn = place(uibutton(botBar, "Text", "Fly mission", "Tag", "fly_mission", ...
        "ButtonPushedFcn", @(~, ~) onFlyMission()), 1, 2);
    if isempty(missions), flyMissionBtn.Enable = "off"; end
    qualityBtn = place(uibutton(botBar, "Text", "Control quality page", "Tag", "quality", ...
        "Enable", "off", "ButtonPushedFcn", @(~, ~) onQuality()), 1, 4);

    foot = place(uigridlayout(root, [1, 2], "ColumnWidth", {60, "1x"}, "RowHeight", {"1x"}, "ColumnSpacing", 0, ...
        "Padding", [0 0 0 0], "BackgroundColor", paper), 3, 1);
    statusLbl = place(uilabel(foot, "Text", defaultStatus, "Tag", "status", "FontColor", muted), 1, 2);
    clock = place(uihtml(foot, "HTMLSource", clockPage(), "Data", false, "Tag", "clock"), 1, 1);
    foot.ColumnWidth = {0, "1x"};
    setappdata(fig, "progress", @showPhase);
    refreshAll();

    function onEdit(name, val, fromSlider)
        if flying(), refreshOne(name); return, end   % the test flight has its own k: a change now would be lost
        if ~follow(), return, end
        if fromSlider, val = roundStep(val, rowMap.(name)); end
        try
            tuning_apply(m, d, struct(name, val));
        catch cause
            refreshOne(name); setStatus(cause.message, true); return
        end
        if val ~= cur.(name), pushUndo(cur); cur.(name) = val; end
        refreshOne(name); refreshCount(); setDrop.Value = matchSet(cur); setStatus(defaultStatus, false);
    end

    function onSetChanged(event)
        chosen = string(setDrop.Value);
        if flying(), setDrop.Value = event.PreviousValue; return, end
        if ~follow() || chosen == "Own values", setDrop.Value = matchSet(cur); return, end
        try
            known = find(string({d.sets.label}) == chosen, 1);
            if ~isempty(known), target = builtInValues(known); else, target = pickTable(tuning_sets(d, "load", chosen)); end
            applyAll(target, chosen);
        catch cause
            setDrop.Value = matchSet(cur); setStatus(cause.message, true);
        end
    end

    function onSave()
        if flying() || ~follow(), return, end
        lbl = strip(string(labelField.Value));
        if lbl == "Own values", setStatus("Choose another name for the gain set.", true); return, end
        try
            tuning_sets(d, "save", lbl, cur);
        catch cause
            setStatus(cause.message, true); return
        end
        setDrop.Items = setItems(); setDrop.Value = lbl; labelField.Value = "";
        setStatus("Saved gain set """ + lbl + """.", false);
    end

    function onUndo()
        if flying() || ~follow() || isempty(undoStack), return, end
        prev = undoStack{end};
        try
            tuning_apply(m, d, prev);
        catch cause
            setStatus(cause.message, true); return
        end
        undoStack(end) = []; cur = prev;
        refreshAll(); setDrop.Value = matchSet(cur);
        if isempty(undoStack), undoBtn.Enable = "off"; end
        setStatus(defaultStatus, false);
    end

    function onDefaults()
        if flying() || ~follow(), return, end
        try
            applyAll(def, matchSet(def));
        catch cause
            setStatus(cause.message, true);
        end
    end

    function onStepChanged(event)
        if flying(), stepDrop.Value = event.PreviousValue; return, end
        step = currentStep();
        sizeField.Limits = [0, Inf]; sizeField.Value = step.size; sizeField.Limits = [0, step.max];
        stepUnitLbl.Text = string(step.unit);
        if isempty(lastStep), ylabel(ax, string(step.label) + " (" + string(step.unit) + ")"); end
    end

    function onFlyStep()
        if flying() || ~follow(), return, end
        step = currentStep(); sz = sizeField.Value; gains = cur; wall = tic;
        finish = beginFlight();   % ends the flight for the window, also after Ctrl+C
        try
            r = fly.step(m, d, step, sz, gains);
        catch cause
            setStatus(cause.message, true); return
        end
        if ~isvalid(fig), return, end
        if ~isempty(lastStep) && lastStep.label == string(step.label) && lastStep.size == sz
            prevStep = lastStep;
        else
            prevStep = [];
        end
        lastStep = struct("label", string(step.label), "size", sz, "r", r);
        drawStep(); setStatus(sprintf("Step flown, ready after %.0f s.", toc(wall)), false);
        keepLog(finish, r.log);
    end

    function onFlyMission()
        if flying() || ~follow(), return, end
        missionName = string(missionDrop.Value); gains = cur; wall = tic;
        finish = beginFlight();   % ends the flight for the window, also after Ctrl+C
        try
            log = fly.mission(m, d, missionName, gains);
        catch cause
            setStatus(cause.message, true); return
        end
        if ~isvalid(fig), return, end
        setStatus(sprintf("Mission %s flown, ready after %.0f s.", missionName, toc(wall)), false);
        keepLog(finish, log);
    end

    function onQuality()
        if flying() || isempty(lastLog), return, end
        try
            viz.controlQualityPages(eval.controlQuality(lastLog), "Visible", true);
        catch cause
            setStatus(cause.message, true);
        end
    end

    function applyAll(target, dropLabel)
        tuning_apply(m, d, target);
        if ~sameStruct(cur, target), pushUndo(cur); end
        cur = target; refreshAll(); setDrop.Value = dropLabel; setStatus(defaultStatus, false);
    end

    function pushUndo(snapshot)
        undoStack{end + 1} = snapshot; undoBtn.Enable = "on";
    end

    function yes = flying()
        % The clock runs exactly while a test flight does.
        yes = isvalid(clock) && clock.Data;
    end

    function finish = beginFlight()
        controls = [flyBtn, flyMissionBtn, qualityBtn, saveBtn, undoBtn, defaultsBtn, setDrop, stepDrop, sizeField, missionDrop];
        states = get(controls, "Enable");
        finish = onCleanup(@() endFlight(controls, states, clock, foot));
        set(controls, "Enable", "off");
        foot.ColumnWidth = {60, "1x"}; clock.Data = true; showPhase("preparing");
    end

    function keepLog(finish, log)
        lastLog = log; delete(finish);   % the controls are back, now with the quality page
        if isvalid(qualityBtn), qualityBtn.Enable = "on"; end
    end

    function showPhase(phase)
        % MATLAB is busy from here to the end of the flight: drawnow brings the text to the window, the clock runs in the page.
        if ~isvalid(fig) || ~flying(), return, end
        if phase == "flying"
            setStatus("Flying the simulation.", false);
        else
            setStatus("Preparing the model. If something in it changed, or on the first flight, it is built first, which takes minutes.", false);
        end
        drawnow
    end

    function ok = follow()
        % Values changed elsewhere (monitor sliders, workspace) come into the window as one change, before anything else happens.
        ok = bdIsLoaded(m);
        if ~ok, setStatus("The model " + m + " is closed. Open it and this window again.", true); return, end
        present = pickTable(get_param(m, "ModelWorkspace").getVariable("k").Value.(d.place));
        if sameStruct(present, cur), return, end
        pushUndo(cur); cur = present; refreshAll(); setDrop.Value = matchSet(cur);
    end

    function drawStep()
        r = lastStep.r; cla(ax); hold(ax, "on");
        hCmd = plot(ax, r.time_s, r.command, "--", "Color", orange, "LineWidth", 1.8, "DisplayName", "command");
        if ~isempty(prevStep)
            hPrev = plot(ax, prevStep.r.time_s, prevStep.r.response, "-", "Color", prevCol, ...
                "LineWidth", 1.8, "DisplayName", "previous flight");
        end
        hThis = plot(ax, r.time_s, r.response, "-", "Color", blue, "LineWidth", 2.6, "DisplayName", "this flight");
        hold(ax, "off"); grid(ax, "on"); xlim(ax, round(r.time_s([1 end]), 2));
        xlabel(ax, "time after the step (s)"); ylabel(ax, lastStep.label + " (" + string(r.unit) + ")");
        if isempty(prevStep), h = [hThis, hCmd]; else, h = [hThis, hPrev, hCmd]; end
        legend(ax, h, "Location", "best");
        rows = repmat("-", 2, 3);
        rows(1, :) = [fmtMetric(r.rise_s, "%.2f s"), fmtMetric(r.overshoot_pct, "%.1f %%"), fmtMetric(r.settle_s, "%.2f s")];
        if ~isempty(prevStep)
            p = prevStep.r;
            rows(2, :) = [fmtMetric(p.rise_s, "%.2f s"), fmtMetric(p.overshoot_pct, "%.1f %%"), fmtMetric(p.settle_s, "%.2f s")];
        end
        metricsTbl.Data = cellstr(rows);
    end

    function refreshAll()
        for n = names, refreshOne(n); end
        refreshCount();
    end

    function refreshOne(name)
        val = cur.(name); f = fields.(name); f.Value = val;
        if val ~= def.(name), f.FontWeight = "bold"; else, f.FontWeight = "normal"; end
        s = sliders.(name);
        if ~isempty(s)
            if val > s.Limits(2) || val < s.Limits(1)
                lim = sliderLimits(rowMap.(name), def.(name), val);
                if ~isempty(lim), s.Limits = lim; end
            end
            s.Value = min(max(val, s.Limits(1)), s.Limits(2));
        end
    end

    function refreshCount()
        nDiff = 0;
        for n = names, if cur.(n) ~= def.(n), nDiff = nDiff + 1; end, end
        countLbl.Text = sprintf("%d of %d values differ from the defaults", nDiff, numel(names));
    end

    function setStatus(msg, isError)
        if ~isvalid(fig), return, end
        statusLbl.Text = string(msg);
        if isError, statusLbl.FontColor = errCol; else, statusLbl.FontColor = muted; end
    end

    function items = setItems()
        saved = tuning_sets(d, "list");
        items = unique([string({d.sets.label}), saved, "Own values"], "stable");
    end

    function vals = builtInValues(idx)
        vals = def; ch = d.sets(idx).changes;
        for n = reshape(string(fieldnames(ch)), 1, [])
            if isfield(vals, n), vals.(n) = double(ch.(n)); end
        end
    end

    function lbl = matchSet(vals)
        lbl = "Own values";
        for iSet = 1:numel(d.sets)
            if sameStruct(vals, builtInValues(iSet)), lbl = string(d.sets(iSet).label); return, end
        end
    end

    function step = currentStep()
        step = d.steps(find(stepLabels == string(stepDrop.Value), 1));
    end

    function out = pickTable(s)
        out = struct();
        for n = names, out.(n) = double(s.(n)); end
    end

    function tf = sameStruct(a, b)
        tf = true;
        for n = names, if a.(n) ~= b.(n), tf = false; return, end, end
    end
end

function h = place(h, row, column)
    h.Layout.Row = row; h.Layout.Column = column;
end

function lim = sliderLimits(row, defVal, val)
    lo = row.min; ref = max(defVal, val);
    if ~isfinite(lo) || ref <= 0 && ~isfinite(row.max), lim = []; return, end
    if isfinite(row.max) && (ref <= 0 || row.max <= 5 * ref)
        hi = row.max;
    else
        x = 3 * ref; scale = 10 ^ (floor(log10(x)) - 1);
        hi = min(str2double(sprintf("%.12g", ceil(x / scale - 1e-12) * scale)), row.max);
    end
    if ~(isfinite(hi) && hi > lo), lim = []; return, end
    lim = [lo, hi];
end

function v = roundStep(val, row)
    if isnan(row.increment)
        v = round(val, 3, "significant");
    else
        v = str2double(sprintf("%.12g", round(val / row.increment) * row.increment));
    end
    v = min(max(v, row.min), row.max);
end

function endFlight(controls, states, clock, foot)
    % Called by onCleanup, so it gets all it needs as inputs. The window may be closed by now.
    if ~isvalid(clock), return, end
    clock.Data = false; foot.ColumnWidth = {0, "1x"};
    for n = 1:numel(controls), controls(n).Enable = states{n}; end
end

function text = clockPage()
    % Seconds since Data became true. The page counts by itself, so the clock also runs while MATLAB builds the model.
    text = "<body style=""margin:0;font:600 12px sans-serif;color:#2e80c2;line-height:24px""><span id=""t""></span><script>" + ...
        "function setup(c){let timer=null,start=0;const t=document.getElementById('t');" + ...
        "const show=()=>{t.textContent=Math.floor((performance.now()-start)/1000)+' s';};" + ...
        "const change=()=>{clearInterval(timer);t.textContent='';if(c.Data){start=performance.now();show();timer=setInterval(show,500);}};" + ...
        "c.addEventListener('DataChanged',change);change();}</script></body>";
end

function s = fmtMetric(v, fmt)
    if isfinite(v), s = sprintf(fmt, v); else, s = "-"; end
end
