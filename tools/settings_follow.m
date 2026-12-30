function settings_follow(p)
%SETTINGS_FOLLOW Selectors of the Variant Subsystems take the levels in p (ADR-0006 D77 rule 5, issue #201).
%   settings_follow(p) runs at every load and reload of the model workspace and at every choice (tools/settings_choose.m).
%   settings_follow(model) takes p from the workspace of the open model; InitFcn calls it, so a p or a selector set by hand
%   never flies the equations of one level with the parameters of another. It also makes such a p tunable and takes p_mode from
%   it (models.pMode). The variables of a Simulink.SimulationInput act after
%   it: tools/flight_input.m sets selector and p of such a run from one value. Under Fast Restart InitFcn runs only when the
%   model compiles, so a selector may change between runs (D77 rule 4).
%   settings_follow() only takes back a dictionary whose only unsaved changes are selectors; CloseFcn calls it, so no question
%   about saving is left over. The selectors live in the dictionary, which stays open when the model closes.
    start = nargin > 0 && (ischar(p) || isstring(p));
    if start
        workspace = get_param(p, "ModelWorkspace");
        p = model_p(p);
        if ~isa(getVariable(workspace, "p"), "Simulink.Parameter"), assignin(workspace, "p", models.tunable(p)); end
        if ~hasVariable(workspace, "p_mode") || ~isequal(getVariable(workspace, "p_mode"), models.pMode(p)), assignin(workspace, "p_mode", models.pMode(p)); end
    end
    dictionary = Simulink.data.dictionary.open("model_data.sldd");
    design = getSection(dictionary, "Design Data");
    rows = unique([models.firstFlightSchedule().level]);
    rows = rows(rows ~= "");
    names = rows;
    for i = 1:numel(rows)
        at = cellstr(split(rows(i), "."));
        names(i) = "variant_" + at{end};
    end
    if nargin > 0   % a missing entry is an error before anything changes
        same = false(size(names));
        for i = 1:numel(names), same(i) = follows(getEntry(design, char(names(i))), level(p, rows(i))); end
        if all(same), return, end
    end
    if ~start && dictionary.HasUnsavedChanges   % not at the start of a run: the model is being compiled with this dictionary
        changed = strings(1, 0);
        for section = ["Design Data", "Other Data", "Configurations"]
            entries = find(getSection(dictionary, section));
            if ~isempty(entries), changed = [changed, string({entries(string({entries.Status}) ~= "Unchanged").Name})]; end %#ok<AGROW>
        end
        if ~isempty(changed) && all(ismember(changed, names)), discardChanges(dictionary); end
    end
    if nargin < 1, return, end
    for i = 1:numel(rows)
        entry = getEntry(design, char(names(i)));
        if ~follows(entry, level(p, rows(i))), setValue(entry, Simulink.Parameter(level(p, rows(i)))); end
    end
end

function yes = follows(entry, member)
    value = getValue(entry).Value;
    yes = isequal(value, member) && string(class(value)) == class(member);
end

function member = level(p, row)
    at = cellstr(split(row, "."));
    member = getfield(p, at{:});
end
