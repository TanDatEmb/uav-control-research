function name = setup_set_name(D, what, values)
%SETUP_SET_NAME Name of the built-in or saved set with exactly these values, else "Own values" (issue #405).
%   name = setup_set_name(D, what, values): what is "vehicle" (tools/vehicle_sets.m) or "gains" (tools/tuning_sets.m), D from
%   tools/setup_description.m. The hover thrust is no part of a gain set.
    name = "Own values";
    for label = setup_set(D, what)
        try
            set = setup_set(D, what, label);
        catch   % a saved file that cannot be read has no values to compare
            continue
        end
        if all(cellfun(@(n) isequal(values.(n), set.(n)), fieldnames(set))), name = label; return, end
    end
end
