function out = tuning_sets(d, what, label, gains)
%TUNING_SETS Own gain sets of tools/tuning_panel.m: JSON files on this computer, outside the repository (issue #356).
%   labels = tuning_sets(d, "list") returns the names of the saved sets of the controller d.name (1xN string).
%   gains = tuning_sets(d, "load", label) returns the struct with all parameters: the saved values over d.defaults.
%   file = tuning_sets(d, "save", label, gains) writes a set; one with the same name is replaced.
%   Folder: tuning_sets in prefdir of MATLAB, or $UCR_TUNING_DIR. A number is written with 17 digits, so a loaded set is bit-identical.
%   Error ids: tuning:action, tuning:label, tuning:file (missing, damaged, or of another controller), tuning:name, tuning:limit.
    folder = string(getenv("UCR_TUNING_DIR"));
    if folder == "", folder = fullfile(prefdir, "tuning_sets"); end
    if ~any(what == ["list", "load", "save"]), error("tuning:action", "Unknown action %s.", what); end
    if what == "list"
        out = strings(1, 0);
        for file = dir(fullfile(folder, "*.json"))'
            label = extractBefore(string(file.name), strlength(file.name) - 4);
            try
                read(d, fullfile(folder, file.name), label);
                out(end + 1) = label; %#ok<AGROW>
            catch   % not a set of this controller
            end
        end
        return
    end
    label = strip(string(label));
    if ~isscalar(label) || isempty(regexp(label, "^\w[\w ,.()-]{0,59}$", "once")) || any(label == [string({d.sets.label}), "Own values"])
        error("tuning:label", "Use letters, digits, spaces and , . ( ) - for the name, and not the name of a built-in set.");
    end
    file = fullfile(folder, label + ".json");
    if what == "load"
        if ~isfile(file), error("tuning:file", "No saved set %s.", label); end
        out = d.defaults;
        values = read(d, file, label);
        for name = string(fieldnames(values))', out.(name) = values.(name); end
        return
    end
    checkValues(d, gains);
    names = string(fieldnames(gains))';
    lines = strings(1, numel(names));
    for i = 1:numel(names), lines(i) = sprintf("    ""%s"": %.17g", names(i), gains.(names(i))); end
    if ~isfolder(folder), mkdir(folder); end
    writelines(["{"; "  ""controller"": " + string(jsonencode(d.name)) + ","; "  ""values"": {"; join(lines, "," + newline); "  }"; "}"], file);
    out = file;
end

function values = read(d, file, label)
    try
        s = jsondecode(fileread(file));
        values = s.values;
        owner = string(s.controller);
    catch
        error("tuning:file", "The file of the set %s cannot be read.", label);
    end
    if ~isscalar(owner) || owner ~= d.name, error("tuning:file", "%s belongs to another controller.", label); end
    checkValues(d, values);
end

function checkValues(d, values)
    if ~isstruct(values) || ~isscalar(values) || isempty(fieldnames(values)), error("tuning:name", "The set holds no values."); end
    for name = string(fieldnames(values))'
        if ~any(d.table.name == name), error("tuning:name", "%s is no parameter of %s.", name, d.name); end
        value = values.(name);
        if ~(isa(value, "double") && isscalar(value) && isreal(value) && isfinite(value))
            error("tuning:limit", "%s must be a finite number.", name);
        end
    end
end
