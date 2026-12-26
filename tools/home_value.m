function text = home_value(p, k, path)
%HOME_VALUE The value at a path of p or k as text, for the tables of the project home page (issue #250).
%   text = home_value(p, k, "p.vehicle.mass_kg"). A scalar prints with 6 digits, a short vector or matrix in full, a
%   long array as its size, a level with its name. A part may have an index: "p.rotor(1).spin_dir". "-" (a signal or a constant in the code) gives "signal".
    if path == "-"
        text = "signal or code constant";
        return
    end
    parts = split(string(path), ".");
    value = struct("p", p, "k", k).(parts(1));
    for name = reshape(parts(2:end), 1, [])
        index = str2double(extractBetween(name, "(", ")"));
        value = value.(extractBefore(name + "(", "("));
        if ~isempty(index), value = value(index); end
    end
    text = format(value);
end

function text = format(value)
    if isenum(value) && isscalar(value)   % first: a level of the model (Simulink.IntEnumType) is also numeric
        text = string(value);
    elseif isnumeric(value) || islogical(value)
        if isscalar(value)
            text = compose("%.6g", double(value));
        elseif isempty(value)
            text = "empty";
        elseif numel(value) <= 12
            text = string(mat2str(double(value), 5));
        else
            text = compose("%s %s", join(string(size(value)), "x"), class(value));
        end
    elseif isstring(value) || ischar(value)
        items = string(value);   % a char vector is one string; reshaping before this would split it into characters
        if isempty(items)
            text = "empty";
        else
            text = join(items(:).', ", ");
        end
    elseif isstruct(value)
        text = "struct with " + numel(fieldnames(value)) + " fields";
    else
        text = string(class(value));
    end
end
