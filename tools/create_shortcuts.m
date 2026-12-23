function create_shortcuts()
%CREATE_SHORTCUTS Write the shortcuts of the open MATLAB project (issue #102): one click for the common jobs.
%   This table is their only source: change it, run create_shortcuts and commit resources/project/. A shortcut that is not
%   in the table is removed. The scripts in tools/shortcuts/ hold no parameter values (ADR-0006 D51).
    list = [ ...   % group, name, file
        "Fly", "Fly first flight", "tools/shortcuts/fly_first_flight.m"; ...
        "Fly", "Fly a case...", "tools/shortcuts/fly_chosen_case.m"; ...
        "Fly", "Run campaign", "tools/shortcuts/fly_campaign.m"; ...
        "Last flight", "Plot last flight", "tools/shortcuts/plot_last_flight.m"; ...
        "Last flight", "3D replay", "tools/shortcuts/replay_last_flight.m"; ...
        "Model", "Open model", "models/uav_first_flight.slx"; ...
        "Model", "Rebuild model", "tools/shortcuts/rebuild_model.m"; ...
        "Model", "Full check (about 1 h)", "tools/check.m"];
    project = currentProject();
    files = fullfile(project.RootFolder, list(:, 3));
    for old = reshape(project.Shortcuts, 1, [])
        if ~ismember(old.File, files)
            removeShortcut(project, old);
        end
    end
    for k = 1:size(list, 1)
        if isempty(findFile(project, files(k)))
            addFile(project, files(k));
        end
        shortcut = [];
        for old = reshape(project.Shortcuts, 1, [])
            if old.File == files(k), shortcut = old; end
        end
        if isempty(shortcut)
            shortcut = addShortcut(project, files(k));
        end
        if shortcut.Name ~= list(k, 2), shortcut.Name = list(k, 2); end
        if shortcut.Group ~= list(k, 1), shortcut.Group = list(k, 1); end
    end
end
