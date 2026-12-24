function found = home_has(p, k, path)
%HOME_HAS True when a path such as "p.vehicle.mass_kg" or "k.gains.MC_ROLL_P" exists (issue #250, tests/projectHomeTest.m).
%   found = home_has(p, k, path) with p and k from home_setup. A path starts with p or k, then field names.
    parts = split(string(path), ".");
    root = struct("p", p, "k", k);
    found = isfield(root, parts(1));
    value = [];
    if found, value = root.(parts(1)); end
    for name = reshape(parts(2:end), 1, [])
        found = found && isstruct(value) && isfield(value, name);
        if ~found, return, end
        value = value.(name);
    end
end
