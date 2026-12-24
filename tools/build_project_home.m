function built = build_project_home(options)
%BUILD_PROJECT_HOME Write docs/project_home.m, the live script that shows the model, its equations and its variables (issue #250).
%   (Root=<folder> reads src/ of another tree, for the tests of the generator.) built = build_project_home() generates the plain-text live script (R2025a format, no .mlx) and writes it to
%   docs/project_home.m. built = build_project_home(Write=false) only returns it. Fields of built:
%     text                the whole file, one string
%     functions           the documented functions, e.g. "ctrl.rateControl", in page order
%     files, paths        file name and full path of each
%     paths_of_symbols    every p./k. path the symbol tables read when the page runs (tests/projectHomeTest.m resolves them)
%   Where the content comes from, so the page never holds a parameter value (ADR-0006 D78 rule 9):
%     equations   the "Home:" block at the end of the help of each function in src/ (format below)
%     values      read from config/ when the page runs: tools/home_setup.m, home_symbols.m, home_variables.m
%     schedule    models.firstFlightSchedule, read when the page runs: tools/home_schedule.m
%   Home: block, at the end of the help, then the line "Doc: docs/project_home.m#<function with _ for .>":
%       %   Home:
%       %     order | 40                       page order (ascending)
%       %     eq | <LaTeX>                     one display equation (rest of the line, so a | is allowed)
%       %     text | <sentence>                a paragraph under the equations (plain text)
%       %     sym | <LaTeX> | meaning | unit | path     path is p.* or k.* of models.loopSetup, "-" for a signal or a constant
%       %                                      in the code
%       %     via | <name>                     a wrapper that the schedule calls instead (found in the call text of a row)
%       %     try | <statement>                a line the page runs and shows; may read p and k
%   Symbols follow the exact scientific notation of the field (C_T, C_P, N_s). The page changes only when this file, a help
%   block or a schedule row changes; tests/projectHomeTest.m fails when docs/project_home.m is not what this returns.
    arguments
        options.Write (1,1) logical = true
        options.Root (1,1) string = string(fileparts(fileparts(mfilename("fullpath"))))
    end
    root = options.Root;
    entries = readEntries(root);
    schedule = readSchedule(root);

    out = string.empty(0, 1);
    out = [out; header()];
    out = [out; startSection(); conventionsSection(); scheduleSection(); variablesSection()];
    pathsOfSymbols = string.empty;
    for e = reshape(entries, 1, [])
        [lines, symbolPaths] = functionSection(e, schedule);
        out = [out; lines]; %#ok<AGROW>
        pathsOfSymbols = [pathsOfSymbols, symbolPaths]; %#ok<AGROW>
    end
    out = [out; closingSection(); appendix(); ];
    text = join(out, newline) + newline;

    built = struct("text", text, "functions", [entries.name], "files", [entries.file], "paths", [entries.path], ...
        "paths_of_symbols", unique(pathsOfSymbols(pathsOfSymbols ~= "-")));
    if options.Write
        folder = fullfile(root, "docs");
        fid = fopen(fullfile(folder, "project_home.m"), "w");
        cleaner = onCleanup(@() fclose(fid));
        fwrite(fid, char(text), "char");
        clear cleaner
    end
end

% ---------------------------------------------------------------------------------------------------------------------
function entries = readEntries(root)
    files = dir(fullfile(root, "src", "**", "*.m"));
    entries = struct("name", {}, "file", {}, "path", {}, "title", {}, "order", {}, "eq", {}, "text", {}, "sym", {}, "try", {}, ...
        "anchor", {}, "link", {}, "via", {});
    for f = reshape(files, 1, [])
        full = string(fullfile(f.folder, f.name));
        relative = extractAfter(full, root + filesep);
        parts = split(relative, filesep);
        if any(parts == "private")
            continue
        end
        lines = readlines(full);
        at = find(strip(lines, "right") == "%   Home:", 1);
        if isempty(at)
            continue
        end
        packages = extractAfter(parts(startsWith(parts, "+")), 1);
        name = join([packages; erase(string(f.name), ".m")], ".");
        e = struct("name", name, "file", string(f.name), "path", full, "title", helpTitle(lines), "order", Inf, ...
            "eq", string.empty, "text", string.empty, "sym", string.empty(0, 4), "try", string.empty, ...
            "anchor", replace(name, ".", "_"), "link", "../" + replace(relative, filesep, "/"), "via", string.empty);
        k = at + 1;
        docLine = "%   Doc: docs/project_home.m#" + replace(name, ".", "_");
        while k <= numel(lines) && strip(lines(k), "right") ~= docLine
            if ~startsWith(lines(k), "%     ") || strip(lines(k)) == "%"
                error("build_project_home:format", "%s line %d: a Home block holds only lines indented by 5 spaces after the %%, closed by '%s'.", name, k, docLine);
            end
            body = strip(extractAfter(lines(k), "%"));
            key = strip(extractBefore(body, " | "));
            value = strip(extractAfter(body, " | "));
            switch key
                case "order", e.order = str2double(value);
                case "eq", e.eq(end+1) = value;
                case "text", e.text(end+1) = value;
                case "try", e.try(end+1) = value;
                case "via", e.via(end+1) = value;
                case "sym"
                    cells = strip(split(value, " | "));
                    if numel(cells) ~= 4
                        error("build_project_home:sym", "%s: a sym line needs 4 fields: %s", name, value);
                    end
                    e.sym(end+1, :) = reshape(cells, 1, 4);
                otherwise
                    error("build_project_home:key", "%s: unknown Home key '%s'.", name, key);
            end
            k = k + 1;
        end
        if k > numel(lines)
            error("build_project_home:format", "%s: the Home block is not closed by '%s'.", name, docLine);
        end
        if isempty(e.eq) || isinf(e.order)
            error("build_project_home:block", "%s: a Home block needs order and at least one eq.", name);
        end
        entries(end+1) = e; %#ok<AGROW>
    end
    if numel(unique([entries.order])) ~= numel(entries)
        error("build_project_home:order", "Two Home blocks have the same order, so the page order would depend on the file system.");
    end
    [~, order] = sort([entries.order]);
    entries = entries(order);
end

function title = helpTitle(lines)
    first = find(startsWith(lines, "function"), 1);
    h1 = strip(extractAfter(lines(first + 1), "%"));
    title = regexprep(h1, "^[A-Z0-9_]+\s+", "");
    title = regexprep(title, "\.$", "");
end

function schedule = readSchedule(root)
    original = path;
    restore = onCleanup(@() path(original));
    addpath(fullfile(root, "src"));
    schedule = models.firstFlightSchedule();
end

% ---------------------------------------------------------------------------------------------------------------------
function lines = header()
    lines = [
        "%[text] # UAV control research: project home"
        "%[text] This page is generated by `tools/build_project_home.m` from the help text of the step functions, the schedule of the model and `config/`. It holds no parameter value: every number below is read from `config/` when you run it. Run the sections to fill the tables."
        "%[text:tableOfContents]{""heading"":""Contents""}"
        ];
end

function lines = startSection()
    lines = [
        "%%"
        "%[text] ## Start"
        "%[text] Run this section first: it reads the parameters from `config/` once, and every table below uses them."
        "[p, k] = home_setup();"
        "%%"
        "%[text] ## Open the model"
        "%[text] The button opens `models/uav_first_flight.slx` (only on a desktop)."
        "  %[control:button:open_model]{""position"":[1,2]}"
        "open_project_home(""model"");"
        ];
end

function lines = conventionsSection()
    lines = [
        "%%"
        "%[text] ## Conventions"
        "%[text] World frame NED (north, east, down), body frame FRD (forward, right, down), quaternion order w x y z, SI units, angles in radians unless a name ends in `_deg` (ADR-0001). Names follow PX4 (ADR-0004). A bus or parameter name in code font is the name in `icd/` or `config/`."
        ];
end

function lines = scheduleSection()
    lines = [
        "%%"
        "%[text] ## The model at a glance"
        "%[text] Four top-level blocks (`scenario`, `flight_stack`, `vehicle`, `logging`) and four rate groups (ADR-0006 D43, D46). The tables are read from `models.loopSetup` and `models.firstFlightSchedule`, so they follow the code."
        "table([""g0""; ""g1""; ""g2""; ""g3""], [p.dt0; p.dt1; p.dt2; p.dt3], 1 ./ [p.dt0; p.dt1; p.dt2; p.dt3], VariableNames=[""Group"" ""Step_s"" ""Rate_Hz""])"
        "%%"
        "%[text] ## The schedule"
        "%[text] One row per block, in the order it executes at a shared hit. `Calls` is the function the row runs."
        "home_schedule(p)"
        ];
end

function lines = variablesSection()
    lines = [
        "%%"
        "%[text] ## Variables"
        "%[text] Every value that `models.loopSetup` hands to the model, all of it and not a selection: `p` holds the structural parameters, `k` the tunable values, each name is its path. A new field of `config/` shows up here without a change of this page."
        "home_variables(p, ""p"")"
        "home_variables(k, ""k"")"
        ];
end

function [lines, symbolPaths] = functionSection(e, schedule)
    lines = [
        "%%"
        "%[text] %[text:anchor:" + e.anchor + "] ## " + e.name
        "%[text] " + escapeText(e.title + ".")
        "%[text] Function: [" + e.file + "](" + e.link + "). " + whereItRuns(e, schedule)
        ];
    for eq = e.eq
        lines(end+1, 1) = "%[text]{""align"":""center""} $ " + escapeEquation(eq) + " $"; %#ok<AGROW>
    end
    for t = e.text
        lines(end+1, 1) = "%[text] " + escapeText(t); %#ok<AGROW>
    end
    symbolPaths = string.empty;
    if ~isempty(e.sym)
        lines(end+1, 1) = "%[text:table]"; %#ok<AGROW>
        lines(end+1, 1) = "%[text] | Symbol | Meaning | Unit |"; %#ok<AGROW>
        lines(end+1, 1) = "%[text] | --- | --- | --- |"; %#ok<AGROW>
        for r = 1:size(e.sym, 1)
            lines(end+1, 1) = "%[text] | $ " + escapeEquation(e.sym(r, 1)) + " $ | " + escapeText(e.sym(r, 2)) + " | " ...
                + escapeText(e.sym(r, 3)) + " |"; %#ok<AGROW>
        end
        lines(end+1, 1) = "%[text:table]"; %#ok<AGROW>
        rows = strings(0, 1);
        for r = 1:size(e.sym, 1)
            rows(end+1, 1) = "    """ + e.sym(r, 2) + """, """ + e.sym(r, 3) + """, """ + e.sym(r, 4) + """;"; %#ok<AGROW>
        end
        lines = [lines; "home_symbols(p, k, ["; rows; "    ])"];
        symbolPaths = reshape(e.sym(:, 4), 1, []);
    end
    for statement = e.try
        lines(end+1, 1) = statement; %#ok<AGROW>
    end
end

function text = whereItRuns(e, schedule)
    calls = @(stem) arrayfun(@(r) ~isempty(regexp(string(r.call), "\." + stem + "\(", "once")), schedule);
    hit = calls(extractAfter(e.name, "."));
    for v = e.via
        viaHit = calls(v);
        if ~any(viaHit)
            error("build_project_home:via", "%s: no schedule row calls %s.", e.name, v);
        end
        hit = hit | viaHit;
    end
    hits = schedule(hit);
    if isempty(hits)
        text = "No schedule row calls it directly: it runs inside a function that a block calls, or at set-up.";
        return
    end
    names = arrayfun(@(r) "`" + string(r.scope) + "/" + string(r.block) + "`", hits);
    text = "Schedule row: " + join(unique(names, "stable"), ", ") + ".";
end

function lines = closingSection()
    lines = [
        "%%"
        "%[text] ## Where to go next"
        "%[text] The project shortcuts (Project tab) fly the first flight, plot and replay it, open this page and switch whether the project opens it at start. The Simulink guide is `docs/SIMULINK_GUIDE.md`; decisions are in `docs/adr/`."
        ];
end

function lines = appendix()
    lines = [
        ""
        "%[appendix]{""version"":""1.0""}"
        "%---"
        "%[metadata:view]"
        "%   data: {""layout"":""inline""}"
        "%---"
        "%[control:button:open_model]"
        "%   data: {""label"":""Open the model"",""run"":""Section""}"
        "%---"
        ];
end

% ---------------------------------------------------------------------------------------------------------------------
function s = escapeText(s)
    % Text between two $ is an inline equation (a plain sentence never holds a $).
    parts = split(s, "$");
    for i = 1:numel(parts)
        if mod(i, 2) == 1
            parts(i) = escapePlain(parts(i));
        else
            parts(i) = "$ " + escapeEquation(parts(i)) + " $";
        end
    end
    s = join(parts, "");
end

function s = escapePlain(s)
    s = replace(s, "\", "\\");
    for c = ["*", "_", "[", "]", "`"]
        s = replace(s, c, "\" + c);
    end
end

function s = escapeEquation(s)
    s = replace(s, "\", "\\");
    s = replace(s, "_", "\_");
    s = replace(s, "*", "\*");
end
