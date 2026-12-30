function result = vehicle_sets(d, action, name, values)
%VEHICLE_SETS Save and load named vehicle configurations of tools/vehicle_panel.m (issue #355).
%   names = vehicle_sets(d, "list")            names of the saved configurations, sorted
%   vehicle_sets(d, "save", name, values)      writes values (struct as d.defaults) under name
%   values = vehicle_sets(d, "load", name)     reads it back; fields missing in the file keep the default of d
%   Files are <folder>/<name>.mat, the folder is fullfile(userpath-independent prefdir, "uav_vehicle_sets"), so config/ is never
%   changed. A name has letters, digits, "_", "-" or space, 1 to 40 characters. Error ids: vehicle_sets:name, vehicle_sets:file.
    folder = fullfile(prefdir, "uav_vehicle_sets");
    switch string(action)
        case "list"
            files = dir(fullfile(folder, "*.mat"));
            result = sort(string(erase({files.name}, ".mat")));
            result = reshape(result, 1, []);
        case "save"
            checkName(name);
            if ~isfolder(folder), mkdir(folder); end
            vehicle = values; %#ok<NASGU>
            save(fullfile(folder, name + ".mat"), "vehicle");
            result = [];
        case "load"
            checkName(name);
            file = fullfile(folder, name + ".mat");
            if ~isfile(file), error("vehicle_sets:file", "No saved configuration %s.", name); end
            loaded = load(file, "vehicle").vehicle;
            result = d.defaults;
            for f = string(fieldnames(result))'
                if isfield(loaded, f), result.(f) = loaded.(f); end
            end
        otherwise
            error("vehicle_sets:name", "Unknown action %s.", string(action));
    end
end

function checkName(name)
    name = string(name);
    if ~isscalar(name) || ismissing(name) || strip(name) ~= name || ~isequal(regexp(name, "^[A-Za-z0-9_\- ]{1,40}$", "once"), 1)
        error("vehicle_sets:name", "A name has 1 to 40 letters, digits, spaces, _ or -.");
    end
end
