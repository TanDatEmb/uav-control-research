function settings_follow(p)
%SETTINGS_FOLLOW Selectors of the Variant Subsystems take the levels in p (ADR-0006 D77 rule 5, issue #201).
%   The code of the model workspace calls it at every load and reload, settings_choose at every choice. The selectors live in the
%   dictionary, which stays open when the model closes: without this call a new model would fly the levels chosen before with the
%   parameters of L0. A dictionary whose only unsaved changes are selectors is taken back to its file first, so no question about
%   saving it is left over. Without p only this last step runs: the model calls it when it closes.
    dictionary = Simulink.data.dictionary.open("model_data.sldd");
    design = getSection(dictionary, "Design Data");
    rows = unique([models.firstFlightSchedule().level]);
    rows = rows(rows ~= "");
    names = rows;
    for i = 1:numel(rows)
        at = cellstr(split(rows(i), "."));
        names(i) = "variant_" + at{end};
    end
    if nargin > 0, for name = names, getEntry(design, char(name)); end, end   % a missing entry is an error before anything changes
    if dictionary.HasUnsavedChanges
        changed = strings(1, 0);
        for section = ["Design Data", "Other Data", "Configurations"]
            entries = find(getSection(dictionary, section));
            if ~isempty(entries), changed = [changed, string({entries(string({entries.Status}) ~= "Unchanged").Name})]; end %#ok<AGROW>
        end
        if ~isempty(changed) && all(ismember(changed, names)), discardChanges(dictionary); end
    end
    if nargin < 1, return, end
    for i = 1:numel(rows)
        at = cellstr(split(rows(i), "."));
        entry = getEntry(design, char(names(i)));
        old = getValue(entry).Value;
        new = getfield(p, at{:});
        if ~isequal(old, new) || string(class(old)) ~= class(new), setValue(entry, Simulink.Parameter(new)); end
    end
end
