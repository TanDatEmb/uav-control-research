function settings_check(m)
%SETTINGS_CHECK Error when a selector of a Variant Subsystem and the level in p differ (ADR-0006 D77 rule 5, issue #201).
%   InitFcn of the model calls it, so no run compiles with the equations of one level and the parameters of another. It sees
%   the variables of a Simulink.SimulationInput too. Under Fast Restart it runs only when the model compiles, so a selector may
%   change between runs (D77 rule 4). Error id: settings_check:levels.
    levels = settings_now(m);
    for part = string(fieldnames(levels))'
        selector = evalinGlobalScope(m, "variant_" + part).Value;
        if ~isequal(selector, levels.(part)) || string(class(selector)) ~= class(levels.(part))
            error("settings_check:levels", "variant_%s selects %s, but p has the level %s. Double-click the block settings and press OK.", ...
                part, string(selector), string(levels.(part)));
        end
    end
end
