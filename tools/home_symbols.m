function result = home_symbols(p, k, name)
%HOME_SYMBOLS Symbols of one equation with their values, read from config/ when the page runs (issue #250).
%   result = home_symbols(p, k, "ctrl.rateControl") reads the sym lines of the Home: block in the help of the function and
%   returns a table: Symbol (plain text), Value (from the path of the line in p or k, see models.loopSetup), Unit, Meaning and Source (the
%   path, "-" for a signal); the long Source is last so that a narrow view cuts it, not the meaning. The page holds the function name, never a value.
    file = string(which(name));
    block = home_block(file, name);
    rows = block.sym;
    value = strings(size(rows, 1), 1);
    for r = 1:size(rows, 1)
        value(r) = home_value(p, k, rows(r, 4));
    end
    result = table(categorical(rows(:, 5)), categorical(value), categorical(rows(:, 3)), categorical(rows(:, 2)), ...
        categorical(rows(:, 4)), VariableNames=["Symbol" "Value" "Unit" "Meaning" "Source"]);
end
