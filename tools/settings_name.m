function name = settings_name(levels)
%SETTINGS_NAME Name of the set in tools/variant_sets.m with exactly these levels, else "custom" (issue #201).
    name = "custom";
    sets = variant_sets();
    for candidate = string(fieldnames(sets))'
        if all(arrayfun(@(part) levels.(part) == sets.(candidate).(part), string(fieldnames(sets.(candidate)))'))
            name = candidate;
        end
    end
end
