function result = home_levels()
%HOME_LEVELS The named variant sets of the model as a table, for the project home page (issue #321).
%   result = home_levels() has one row per swappable part and one column per set of variant_sets, with the names of the levels.
    sets = variant_sets();
    names = string(fieldnames(sets));
    parts = string(fieldnames(sets.(names(1))));
    result = table(categorical(parts), VariableNames="Part");
    for name = names'
        result.(name) = categorical(arrayfun(@(part) string(sets.(name).(part)), parts));
    end
end
