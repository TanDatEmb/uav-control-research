function settings_check(m)
%SETTINGS_CHECK Error when a selector of a Variant Subsystem and the level in p differ (ADR-0006 D77 rule 5, issue #201).
%   InitFcn of the model calls it, so the Run button never compiles the equations of one level with the parameters of another.
%   It reads the open dictionary and the open model. The variables of a Simulink.SimulationInput are not visible to a callback
%   (R2025b); tools/flight_input.m sets selector and p of such a run from one value. Under Fast Restart it runs only when the
%   model compiles, so a selector may change between runs (D77 rule 4). Error id: settings_check:levels.
    levels = settings_now(m);
    design = getSection(Simulink.data.dictionary.open("model_data.sldd"), "Design Data");
    for part = string(fieldnames(levels))'
        selector = getValue(getEntry(design, char("variant_" + part))).Value;
        if ~isequal(selector, levels.(part)) || string(class(selector)) ~= class(levels.(part))
            error("settings_check:levels", "variant_%s selects %s, but p has the level %s. Double-click the block settings and press OK.", ...
                part, string(selector), string(levels.(part)));
        end
    end
end
