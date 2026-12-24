function e = home_block(file, name)
%HOME_BLOCK The Home: block of the help of a function, for the project home page (issue #250).
%   e = home_block(file, name) reads the file (full path) of the function name ("ctrl.rateControl") and returns a struct, or []
%   when its help has no "%   Home:" block. Fields: name, title (the first help line without the function name), order, eq, text,
%   sym (N-by-5 string: LaTeX symbol, meaning, unit, path, plain-text symbol), try, via. The format is in the help of
%   tools/build_project_home.m. Error ids: build_project_home:format, :sym, :key, :block.
    lines = readlines(file);
    at = find(strip(lines, "right") == "%   Home:", 1);
    e = [];
    if isempty(at)
        return
    end
    e = struct("name", string(name), "title", helpTitle(lines), "order", Inf, "eq", string.empty, "text", string.empty, ...
        "sym", string.empty(0, 5), "try", string.empty, "via", string.empty);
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
                e.sym(end+1, :) = [reshape(cells, 1, 4), plain(cells(1))];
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
end

function title = helpTitle(lines)
    first = find(startsWith(lines, "function"), 1);
    h1 = strip(extractAfter(lines(first + 1), "%"));
    title = regexprep(h1, "^[A-Z0-9_]+\s+", "");
    title = regexprep(title, "\.$", "");
end

function s = plain(latex)
    % Plain-text form of a LaTeX symbol: \omega_{n} -> omega_n, \mathbf{r}_i -> r_i, C_T^{CA} -> C_T^CA.
    s = regexprep(latex, "\\(mathbf|vec|mathrm|hat)\{([^}]*)\}", "$2");
    s = regexprep(s, "\\([A-Za-z]+)", "$1");
    s = regexprep(s, "_\{([^}]*)\}", "_$1");
    s = regexprep(s, "\^\{([^}]*)\}", "^$1");
    s = erase(s, " ");
end
