function create_shortcuts()
%CREATE_SHORTCUTS Write the shortcuts of the open MATLAB project (issue #102): one click for the common jobs.
%   This table is their only source: change it, run create_shortcuts and commit resources/project/. A shortcut that is not
%   in the table is removed. The scripts in tools/shortcuts/ hold no parameter values (ADR-0006 D51).
%   It also makes sure that the project home page is a startup file of the project (#321).
%   Error ids: create_shortcuts:project (another project is open), create_shortcuts:file (a file of the table is missing).
    list = [ ...   % group, name, file
        "Fly", "Fly first flight", "tools/shortcuts/fly_first_flight.m"; ...
        "Fly", "Fly a case...", "tools/shortcuts/fly_chosen_case.m"; ...
        "Fly", "Run campaign", "tools/shortcuts/fly_campaign.m"; ...
        "Last flight", "Analyze last flight", "tools/shortcuts/analyze_last_flight_shortcut.m"; ...
        "Last flight", "Plot last flight", "tools/shortcuts/plot_last_flight.m"; ...
        "Last flight", "3D replay", "tools/shortcuts/replay_last_flight.m"; ...
        "Model", "Project home", "tools/shortcuts/show_project_home.m"; ...
        "Model", "Tune gains", "tools/shortcuts/tune_gains.m"; ...
        "Model", "Home at start on/off", "tools/shortcuts/toggle_home_at_start.m"; ...
        "Model", "Open model", "models/uav_first_flight.slx"; ...
        "Model", "Vehicle configuration", "tools/shortcuts/vehicle_configuration.m"; ...
        "Model", "Full check (about 1 h)", "tools/check.m"];
    project = currentProject();
    root = string(fileparts(fileparts(mfilename("fullpath"))));
    if project.RootFolder ~= root   % before any change: this would remove the shortcuts of the other project
        error("create_shortcuts:project", "The open project is %s, not %s.", project.RootFolder, root);
    end
    files = fullfile(root, list(:, 3));
    atStart = fullfile(root, "tools", "shortcuts", "home_at_project_start.m");
    needed = [files; atStart];
    if ~all(isfile(needed))
        error("create_shortcuts:file", "Missing: %s", join(needed(~isfile(needed)), ", "));
    end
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
    if isempty(findFile(project, atStart))
        addFile(project, atStart);
    end
    if ~any(string(project.StartupFiles) == atStart)
        addStartupFile(project, atStart);
    end
end
