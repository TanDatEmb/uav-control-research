function st = busStruct(name)
%BUSSTRUCT A zero-filled struct with the fields, classes and sizes of the ICD bus `name` (test support).
%   Dimensions n become n-by-1 columns, boolean elements false. Used to build inputs and to compare outputs.
    elements = icd_buses().(name).Elements;
    st = struct();
    for k = 1:numel(elements)
        n = prod(elements(k).Dimensions);
        if string(elements(k).DataType) == "boolean"
            st.(elements(k).Name) = false(n, 1);
        elseif startsWith(elements(k).DataType, "Bus: ")
            st.(elements(k).Name) = repmat(px4test.busStruct(extractAfter(string(elements(k).DataType), "Bus: ")), n, 1);
        else
            st.(elements(k).Name) = zeros(n, 1, char(elements(k).DataType));
        end
    end
end
