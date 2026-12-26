function result = open_project_home(action)
%OPEN_PROJECT_HOME Open the project home page and the model, or switch whether the project does so at start (issue #250).
%   open_project_home()          opens the model, then docs/project_home.m in front of it (a project shortcut does this)
%   open_project_home("startup") only the page, and only when the switch is on; a startup file of the project calls it
%   open_project_home("model")   only the model (the button of the page)
%   open_project_home("off")     the project no longer opens the page at start; "on" turns it back on
%   on = open_project_home("status") returns the switch (default on)
%   The switch is a MATLAB preference of the user (group uav_control_research, name home_at_start), not a file of the repo.
%   Without a desktop (matlab -batch, check) nothing opens: the actions return at once. Error ids: none.
    arguments
        action (1, 1) string {mustBeMember(action, ["open", "startup", "model", "on", "off", "status"])} = "open"
    end
    group = "uav_control_research";
    name = "home_at_start";
    switch action
        case "on"
            setpref(group, name, true);
            result = true;
            return
        case "off"
            setpref(group, name, false);
            result = false;
            return
        case "status"
            result = getpref(group, name, true);
            return
    end
    result = home_should_open(action, usejava("desktop"), batchStartupOptionUsed, getpref(group, name, true));
    if ~result
        return
    end
    root = string(fileparts(fileparts(mfilename("fullpath"))));
    if action ~= "startup"   % at the start the page comes up at once; its button opens the model
        open_system(fullfile(root, "models", "uav_first_flight.slx"));   % model first: the page opens in front of it
    end
    if action ~= "model"
        matlab.desktop.editor.openDocument(char(fullfile(root, "docs", "project_home.m")));
    end
end
