function out = setup_set(D, what, label)
%SETUP_SET The sets that the window Flight setup offers: those that come with the model, then the saved ones (issue #405).
%   labels = setup_set(D, what)         1xN string; what is "vehicle" or "gains", D from tools/setup_description.m
%   values = setup_set(D, what, label)  all values of one set (tools/vehicle_sets.m, tools/tuning_sets.m read the saved ones)
    if what == "vehicle", d = D.vehicle; saved = @vehicle_sets; else, d = D.controller; saved = @tuning_sets; end
    builtin = string({d.sets.label});
    if nargin < 3
        out = [builtin, reshape(string(saved(d, "list")), 1, [])];
        return
    end
    i = find(builtin == label, 1);
    if isempty(i), out = saved(d, "load", label); return, end
    out = d.defaults;
    changes = d.sets(i).changes;
    for name = string(fieldnames(changes))', out.(name) = changes.(name); end
end
