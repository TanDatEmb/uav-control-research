function result = home_values(p, k, paths)
%HOME_VALUES Values of a few parameters as a table, for the live scripts in docs/live (issue #321).
%   result = home_values(p, k, ["p.vehicle.mass_kg", "k.gains.MC_ROLL_P"]) reads each path from p and k (home_setup), so a
%   page never holds a typed value. Columns: Parameter (the path) and Value (home_value).
    arguments
        p (1, 1) struct
        k (1, 1) struct
        paths string
    end
    paths = paths(:);
    values = strings(numel(paths), 1);
    for i = 1:numel(paths)
        values(i) = home_value(p, k, paths(i));
    end
    result = table(categorical(paths), categorical(values), VariableNames=["Parameter" "Value"]);
end
