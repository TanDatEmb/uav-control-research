function out = mission_sets(what, name, choice)
%MISSION_SETS Own missions of the window Flight setup: JSON files on this computer, outside the repository (issue #416).
%   names = mission_sets("list")          names of the saved missions (1xN string)
%   mission_sets("save", name, choice)    choice is S.mission of tools/setup_state.m; a file with the same name is replaced
%   choice = mission_sets("load", name)   checks the order of the steps and every value (tools/mission_from_plan.m)
%   The field title of choice.own is the name.
%   A file holds the mission it started from and its plan (tools/mission_plan.m).
%   Folder: mission_sets in prefdir of MATLAB, or $UCR_MISSION_DIR. Error ids: mission:name, mission:file, and those of mission_from_plan.
    folder = string(getenv("UCR_MISSION_DIR"));
    if folder == "", folder = fullfile(prefdir, "mission_sets"); end
    if what == "list"
        files = dir(fullfile(folder, "*.json"));
        out = reshape(sort(erase(string({files.name}), ".json")), 1, []);
        return
    end
    name = strip(string(name));
    if isempty(regexp(name, "^\w[\w ,.()-]{0,59}$", "once")) || any(name == [mission_names(), string({first_flight_cases().name})])
        error("mission:name", "Use letters, digits, spaces and , . ( ) - for the name, and not the name of a built-in flight.");
    end
    file = fullfile(folder, name + ".json");
    switch what
        case "save"
            if ~isfolder(folder), mkdir(folder); end
            mission = setup_mission(choice);
            plan = mission_plan(mission);
            kinds = [mission_plan(feval(choice.flight)).steps.kind];
            file_ = rmfield(feval(choice.flight).segments, "start_s");
            for i = 1:numel(plan.steps)   % where the step is in the file of the flight, from which it is read again
                same = find(arrayfun(@(g) isequaln(g, rmfield(mission.segments(i), "start_s")), file_(:)') & kinds == plan.steps(i).kind, 1);
                if isempty(same), same = 0; end
                plan.steps(i).from = same;
            end
            writelines(jsonencode(struct("flight", choice.flight, "plan", plan), "PrettyPrint", true), file);
            out = file;
        case "load"
            if ~isfile(file), error("mission:file", "No saved mission %s.", name); end
            try
                s = jsondecode(fileread(file));
                flight = string(s.flight);
                plan = mission_plan_read(s.plan);
            catch
                error("mission:file", "The file of the mission %s cannot be read.", name);
            end
            if ~any(flight == mission_names()), error("mission:file", "%s starts from the mission %s, which does not exist.", name, flight); end
            own = setup_own(flight, mission_from_plan(feval(flight), plan));
            if ~isempty(own), own.title = name; end
            out = struct("flight", flight, "own", own);
    end
end
