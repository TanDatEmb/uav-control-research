function result = home_symbols(p, k, rows)
%HOME_SYMBOLS Value table of the symbols of one equation, read from config/ when the page runs (issue #250).
%   result = home_symbols(p, k, rows) with rows an N-by-3 string array [meaning, unit, path]; path is "p.vehicle.mass_kg" or
%   "k.gains.MC_ROLL_P" (see models.loopSetup), "-" for a signal. The page holds the path, never the value.
    value = strings(size(rows, 1), 1);
    for r = 1:size(rows, 1)
        value(r) = home_value(p, k, rows(r, 3));
    end
    result = table(cellstr(rows(:, 1)), cellstr(value), cellstr(rows(:, 2)), cellstr(rows(:, 3)), VariableNames=["Meaning" "Value" "Unit" "Source"]);
end
