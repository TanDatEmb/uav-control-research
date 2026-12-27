function fig = settings_dialog(m)
%SETTINGS_DIALOG Dialog of the block settings: the flight and the level of each part of the model (issue #201).
%   OK hands the choice to tools/settings_choose.m. A set fills in all parts; changing one part makes the set "custom".
    m = string(m);
    delete(findall(groot, "Type", "figure", "Tag", "settings"));   % one dialog at a time: an old one would undo a later choice
    root = string(fileparts(fileparts(mfilename("fullpath"))));
    originalPath = path;
    restorePath = onCleanup(@() path(originalPath));
    addpath(genpath(fullfile(root, "config")));
    cases = first_flight_cases();
    clear restorePath
    [now, flight] = settings_now(m);
    sets = variant_sets();
    rows = ["propeller", "Propeller"; "motor", "Motor and ESC"; "rotor_body", "Rotor on the body"; "battery", "Battery"; ...
        "atmosphere", "Air density"; "wind", "Wind"; "body_aero", "Drag of the body"; "airmode", "Airmode (MC_AIRMODE)"; ...
        "esc_status", "ESC telemetry"];
    fig = uifigure("Name", "Settings", "Position", [300 200 560 542], "Color", [0.965 0.97 0.976], "Tag", "settings", "Resize", "off", ...
        "Theme", "light");   % the colours below are for a light window, also when MATLAB is dark
    grid = uigridlayout(fig, [size(rows, 1) + 5, 2], "ColumnWidth", {190, "1x"}, "RowHeight", [repmat({28}, 1, size(rows, 1) + 3), {40, 32}], ...
        "RowSpacing", 8, "Padding", [20 16 20 16], "BackgroundColor", fig.Color);
    uilabel(grid, "Text", "Settings", "FontSize", 17, "FontWeight", "bold", "FontColor", [0.12 0.23 0.37]);
    place(uilabel(grid, "Text", ""), 1, 2);
    place(uilabel(grid, "Text", "Flight"), 2, 1);
    choice.flight = place(uidropdown(grid, "Items", [cases.name, mission_names()], "Value", flight, "Tag", "flight"), 2, 2);
    place(uilabel(grid, "Text", "Model set"), 3, 1);
    names = string(fieldnames(sets))';
    choice.set = place(uidropdown(grid, "Items", [names, "custom"], "Tag", "set", "ValueChangedFcn", @(~, ~) useSet()), 3, 2);
    for i = 1:size(rows, 1)
        part = rows(i, 1);
        place(uilabel(grid, "Text", rows(i, 2)), i + 3, 1);
        members = enumeration(class(now.(part)));
        texts = "L" + string(double(members)) + "  " + string(members);
        if any(part == ["airmode", "esc_status"]), texts = string(double(members)) + "  " + string(members); end   % no level of detail
        if part == "motor", texts = texts + " + " + string(enumeration("propulsion.EscModel")); end
        choice.(part) = place(uidropdown(grid, "Items", texts, "ItemsData", 1:numel(members), "UserData", members, "Tag", part, ...
            "ValueChangedFcn", @(~, ~) showSet()), i + 3, 2);
    end
    note = place(uilabel(grid, "Text", "Numbers such as mass or gains stay in config/. A choice is lost when the model closes.", ...
        "FontColor", [0.35 0.41 0.47], "WordWrap", "on", "Tag", "note"), size(rows, 1) + 4, [1 2]);
    place(uibutton(grid, "Text", "Cancel", "Tag", "cancel", "ButtonPushedFcn", @(~, ~) delete(fig)), size(rows, 1) + 5, 1);
    place(uibutton(grid, "Text", "OK", "Tag", "ok", "BackgroundColor", [0.18 0.5 0.76], "FontColor", "w", "ButtonPushedFcn", @(~, ~) accept()), ...
        size(rows, 1) + 5, 2);
    fill(now);
    showSet();

    function fill(levels)
        for q = rows(:, 1)', choice.(q).Value = find(choice.(q).UserData == levels.(q)); end
    end

    function levels = picked()
        for q = rows(:, 1)', levels.(q) = choice.(q).UserData(choice.(q).Value); end
        escs = enumeration("propulsion.EscModel");   % motor and ESC change together (tools/variant_sets.m)
        levels.esc = escs(choice.motor.Value);
    end

    function useSet()
        if string(choice.set.Value) ~= "custom", fill(sets.(choice.set.Value)); end
    end

    function showSet()
        choice.set.Value = settings_name(picked());
    end

    function accept()
        try
            settings_choose(m, string(choice.flight.Value), picked());
        catch cause
            note.Text = cause.message;
            note.FontColor = [0.75 0.2 0.15];
            return
        end
        delete(fig);
    end
end

function h = place(h, row, column)
    h.Layout.Row = row;
    h.Layout.Column = column;
end
