function result = home_variables(values, root)
%HOME_VARIABLES Every field of a config struct as a table, for the Variables section of the project home page (issue #250).
%   result = home_variables(values, "p.vehicle") lists the leaves of the struct values (names joined with dots, prefixed by
%   root) with their value from home_value. The page prints it when it runs.
    names = string.empty(0, 1);
    texts = string.empty(0, 1);
    [names, texts] = walk(values, string(root), names, texts);
    result = table(categorical(names), categorical(texts), VariableNames=["Name" "Value"]);
end

function [names, texts] = walk(values, prefix, names, texts)
    for field = reshape(string(fieldnames(values)), 1, [])
        item = values.(field);
        if isstruct(item) && isscalar(item)
            [names, texts] = walk(item, prefix + "." + field, names, texts);
        elseif isstruct(item) && ~isempty(item)
            for i = 1:numel(item)
                [names, texts] = walk(item(i), prefix + "." + field + "(" + i + ")", names, texts);
            end
        else
            names(end+1, 1) = prefix + "." + field; %#ok<AGROW>
            texts(end+1, 1) = home_value(struct("x", {item}), [], "p.x"); %#ok<AGROW>
        end
    end
end
