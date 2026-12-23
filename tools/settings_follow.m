function settings_follow(p)
%SETTINGS_FOLLOW Selectors of the Variant Subsystems take the levels in p (ADR-0006 D77 rule 5, issue #201).
%   The code of the model workspace calls it at every load and reload, settings_choose at every choice. The selectors live in the
%   dictionary, which stays open when the model closes: without this call a new model would fly the levels chosen before with the
%   parameters of L0. A dictionary whose only unsaved changes are selectors is taken back to its file first, so no question about
%   saving it is left over.
    dictionary = Simulink.data.dictionary.open("model_data.sldd");
    design = getSection(dictionary, "Design Data");
    rows = unique([models.firstFlightSchedule().level]);
    rows = rows(rows ~= "");
    names = rows;
    for i = 1:numel(rows)
        at = cellstr(split(rows(i), "."));
        names(i) = "variant_" + at{end};
    end
    if dictionary.HasUnsavedChanges
        changed = strings(1, 0);
        for section = ["Design Data", "Other Data", "Configurations"]
            entries = find(getSection(dictionary, section));
            if ~isempty(entries), changed = [changed, string({entries(string({entries.Status}) ~= "Unchanged").Name})]; end %#ok<AGROW>
        end
        if ~isempty(changed) && all(ismember(changed, names)), discardChanges(dictionary); end
    end
    for i = 1:numel(rows)
        at = cellstr(split(rows(i), "."));
        entry = getEntry(design, char(names(i)));
        if getValue(entry).Value ~= getfield(p, at{:}), setValue(entry, Simulink.Parameter(getfield(p, at{:}))); end
    end
end
