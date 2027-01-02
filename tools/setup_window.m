function fig = setup_window(m, fly)
%SETUP_WINDOW One window to set up a flight: flight, vehicle, controller and model levels (issue #405).
%   fig = setup_window(m) opens it for the model m (default models/uav_first_flight.slx, loaded if needed); one window at a time.
%   What the window shows is what the next Run flies: a change acts on the open model at once (tools/setup_apply.m), and what is
%   refused goes back with the reason. Only a vehicle that cannot fly stays in the window alone; Run then waits for valid values. The
%   button at the top right counts and lists what differs from the defaults or from the last Run, and puts single values back.
%   The page is tools/setup_window.html; it sends one message per action and draws the state it gets. The appdata "act" of fig is the
%   same entry for tests: act(struct("do", ...)), and the appdata "view" the last state sent to the page.
%   fly (tests): function in place of tools/tuning_step.m. No file is written except a set that the user saves.
    root = string(fileparts(fileparts(mfilename("fullpath"))));
    addpath(fullfile(root, "src"), genpath(fullfile(root, "config")));   % the project path holds only its root (#395)
    if nargin < 1 || string(m) == ""
        m = "uav_first_flight";
        if ~bdIsLoaded(m), load_system(fullfile(root, "models", m + ".slx")); end
    end
    if nargin < 2, fly = @tuning_step; end
    m = string(m);
    delete(findall(groot, "Type", "figure", "Tag", "setup"));
    D = setup_description();
    S = setup_state(m, D);            % what the window shows
    problem = "";                     % why S.vehicle is not in the model
    undone = {}; redone = {};         % states, newest last
    lastRun = []; ranFrom = "stopped"; compareTo = "defaults";
    note = struct("text", "", "error", false);
    lastStep = []; flying = false; answered = 0; saved = [];

    fig = uifigure("Name", "Flight setup", "Position", [40 40 1440 880], "Theme", "light", "Tag", "setup");
    page = uihtml(uigridlayout(fig, [1 1], "Padding", 0), "HTMLSource", fullfile(root, "tools", "setup_window.html"), "Tag", "page", ...
        "HTMLEventReceivedFcn", @(~, event) act(event.HTMLEventData));
    clock = timer("ExecutionMode", "fixedSpacing", "Period", 0.5, "BusyMode", "drop", "TimerFcn", @(~, ~) tick());
    fig.DeleteFcn = @(~, ~) stopClock(clock);
    setappdata(fig, "act", @act);
    setappdata(fig, "tick", @tick);
    show();
    start(clock);

    function act(q)
        % One message of the page.
        if string(q.do) == "drawn", setappdata(fig, "drawn", q); return, end
        if flying, return, end   % a press that waited for the end of a test step
        note = struct("text", "", "error", false);
        try
            if ~bdIsLoaded(m), error("setup:closed", "The model %s is closed. Open it and this window again.", m); end
            handle(q);
        catch cause
            note = struct("text", string(cause.message), "error", true);
        end
        if isvalid(fig), show(); end
    end

    function handle(q)
        T = S;
        switch string(q.do)
            case "ready", sendEventToHTMLSource(page, "describe", jsonencode(describe())); return
            case "vehicle", T.vehicle.(q.key) = reshape(double(q.value), 1, []);
            case "gains"
                for name = string(fieldnames(q.values))', T.gains.(name) = double(q.values.(name)); end
            case "level"
                members = enumeration(class(T.wanted.(q.key)));
                T.wanted.(q.key) = members(q.value);
                if q.key == "motor", escs = enumeration("propulsion.EscModel"); T.wanted.esc = escs(q.value); end
                T.levels = T.wanted;
            case "levelset"
                T.wanted = D.levelsets(q.value).levels; T.levels = T.wanted;
            case "flight"
                name = string(q.value);
                if any(name == mission_sets("list")), T.mission = mission_sets("load", name); saved = T.mission; else, T.mission = struct("flight", name, "own", []); end
            case "plan"   % the steps and the wind, as JSON text
                answered = q.id;
                plan = mission_plan_read(jsondecode(q.value));
                T.mission.own = setup_own(T.mission.flight, mission_from_plan(setup_mission(T.mission), plan));
            case "newmission"
                plan = mission_plan(mission_turns());
                plan.steps = plan.steps([plan.steps.kind] == "takeoff" | [plan.steps.kind] == "land");
                T.mission = struct("flight", "mission_turns", "own", mission_from_plan(mission_turns(), plan));
                T.mission.own.title = "New mission";
            case "vehicleset", T.vehicle = setup_set(D, "vehicle", string(q.value));
            case "gainset"
                set = setup_set(D, "gains", string(q.value));
                for name = string(fieldnames(set))', T.gains.(name) = set.(name); end
            case "save"
                name = strip(string(q.name));
                if any(name == ["Own values", string({D.vehicle.sets.label}), string({D.controller.sets.label})])
                    error("setup:name", "Choose another name.");
                end
                if q.what == "mission"
                    mission_sets("save", name, S.mission);
                    if ~isempty(S.mission.own), T.mission.own.title = name; put(T); end
                    saved = S.mission;
                    note.text = "Saved " + name + ".";
                    return
                end
                if q.what == "vehicle"
                    vehicle_sets(D.vehicle, "save", name, S.vehicle);
                else
                    tuning_sets(D.controller, "save", name, rmfield(S.gains, "MPC_THR_HOVER"));
                end
                note.text = "Saved " + name + ".";
                return
            case "compare", compareTo = string(q.value); return
            case "putback"
                items = setup_changes(D, base(), S);
                if isfield(q, "key")
                    items = items([items.field] == q.field & [items.key] == q.key);
                else   % the mission at once: value by value it could pass through an order that is refused
                    T.mission = base().mission;
                    items = items([items.field] ~= "mission");
                end
                for item = items, T = setup_put_back(T, base(), item); end
                if any([items.field] == "levels")
                    for item = items([items.field] == "levels"), T.wanted.(item.key) = T.levels.(item.key); end
                    T.wanted.esc = pairedEsc(T.wanted.motor);
                end
            case "undo", step("undo"); return
            case "redo", step("redo"); return
            case "run"
                if problem ~= "", error("setup:vehicle", "%s", problem); end
                set_param(m, "SimulationCommand", "start"); tick(); return
            case "stop", set_param(m, "SimulationCommand", "stop"); return
            case {"analyze", "replay"}, canvas_action(q.do, m); return
            case "fly", flyStep(q); return
            case "quality"
                if ~isempty(lastStep), viz.controlQualityPages(eval.controlQuality(lastStep.log), "Visible", true); end
                return
            otherwise, error("setup:action", "Unknown action %s.", string(q.do));
        end
        before = S;
        put(T);
        if ~isequaln(before, S), undone{end + 1} = before; redone = {}; end
    end

    function esc = pairedEsc(motor)
        escs = enumeration("propulsion.EscModel");
        esc = escs(double(motor) + 1);   % motor and ESC change together (tools/variant_sets.m)
    end

    function put(T)
        % Into the model, all of it or, for a vehicle that cannot fly, all but the vehicle.
        setup_check_vehicle(D, T.vehicle);
        out = vehicle_derived(D.vehicle, T.vehicle);
        inModel = setup_state(m, D);
        try_ = T;
        if ~isempty(out.problems), try_.vehicle = inModel.vehicle; end
        setup_apply(m, D, try_);
        new = setup_state(m, D);
        new.wanted = T.wanted;
        problem = "";
        if ~isempty(out.problems), problem = join(out.problems, " "); new.vehicle = T.vehicle; end
        S = new;
    end

    function step(way)
        from = undone; to = redone;
        if way == "redo", from = redone; to = undone; end
        if isempty(from), return, end
        before = S;
        put(from{end});
        from(end) = []; to{end + 1} = before;
        if way == "redo", redone = from; undone = to; else, undone = from; redone = to; end
    end

    function b = base()
        b = D.defaults;
        if compareTo == "last" && ~isempty(lastRun), b = lastRun; end
    end

    function flyStep(q)
        if problem ~= "", error("setup:vehicle", "%s", problem); end
        test = D.controller.steps(q.step);
        flying = true;
        landed = onCleanup(@() land());
        view = getappdata(fig, "view"); view.flying = true;
        setappdata(fig, "view", view);
        sendEventToHTMLSource(page, "state", jsonencode(view)); drawnow
        r = fly(m, D.controller, test, double(q.size), S.gains);
        if ~isvalid(fig), return, end
        shown = unique(round(linspace(1, numel(r.time_s), 500)));
        lastStep = struct("log", r.log, "view", struct("label", test.label, "unit", r.unit, "size", q.size, "time", r.time_s(shown), ...
            "command", r.command(shown), "response", r.response(shown), "rise_s", r.rise_s, "overshoot_pct", r.overshoot_pct, ...
            "settle_s", r.settle_s, "touched_s", r.touched_s));
    end

    function land(), flying = false; end

    function tick()
        % A Run from anywhere counts as the last Run; a change made elsewhere in the model comes into the window.
        if ~isvalid(fig) || flying || ~bdIsLoaded(m), return, end
        try
            status = string(get_param(m, "SimulationStatus"));
            changed = status ~= ranFrom;
            if changed && ranFrom == "stopped", lastRun = setup_state(m, D); end
            ranFrom = status;
            now_ = setup_state(m, D);
            if problem == "" && ~isequaln(rmfield(now_, "wanted"), rmfield(S, "wanted"))
                for part = string(fieldnames(setup_flight_levels(now_.mission)))'
                    now_.wanted.(part) = S.wanted.(part);   % the mission has its own there; what the user asked for comes back later
                end
                S = now_; changed = true;
            end
            if changed, show(); end
            if status ~= "stopped"
                sendEventToHTMLSource(page, "time", get_param(m, "SimulationTime"));
            end
        catch   % the model closes or compiles: the next tick reads it again
        end
    end

    function show()
        if bdIsLoaded(m)
            view = look();
        else
            view = getappdata(fig, "view"); view.note = note;
        end
        setappdata(fig, "view", view);
        sendEventToHTMLSource(page, "state", jsonencode(view));
    end

    function view = look()
        out = vehicle_derived(D.vehicle, S.vehicle);
        view.vehicle = S.vehicle;
        view.gains = S.gains;
        view.flight = flightName();
        view.missions = cellstr(mission_sets("list"));
        view.plan = [];
        view.answered = answered;   % number of the last plan of the page that was taken or refused
        mission = setup_mission(S.mission);
        if ~isempty(mission)
            view.plan = mission_plan(mission);
            view.plan.steps = num2cell(view.plan.steps);
            view.pushes = isfield(mission, "external_wrench_events");
        end
        view.level = struct();
        for part = D.parts, view.level.(part.part) = find(part.member == string(S.levels.(part.part))); end
        view.changes = num2cell(setup_changes(D, base(), S));
        view.compare = compareTo;
        view.hasRun = ~isempty(lastRun);
        view.undo = ~isempty(undone); view.redo = ~isempty(redone);
        view.problem = problem;
        view.note = note;
        view.status = ranFrom;
        view.flying = false;
        view.derived = struct("thrust_to_weight", out.thrust_to_weight, "hover_thrust", out.hover_thrust, "hover_speed", out.hover_speed_rad_s);
        view.sets = struct("vehicle", {cellstr(setup_set(D, "vehicle"))}, "gains", {cellstr(setup_set(D, "gains"))}, ...
            "vehicleNow", setup_set_name(D, "vehicle", S.vehicle), "gainsNow", setup_set_name(D, "gains", S.gains));
        view.calculated = calculated(out);
        view.lag = lagNote();
        view.step = [];
        if ~isempty(lastStep), view.step = lastStep.view; end
        p = model_p(m);
        view.duration = p.n_steps * p.dt0;
        view.forced = fieldnames(setup_flight_levels(S.mission));
        view.wind = windOf(p);
    end

    function name = flightName()
        % The mission as the page names it; with changes of the user it has another name than its file, so the file can be chosen again.
        name = S.mission.flight;
        own = S.mission.own;
        if isempty(own), return, end
        if isfield(own, "title"), name = own.title; end
        if name ~= "New mission" && ~isequaln(S.mission, saved), name = name + ", changed"; end
    end

    function rows = calculated(out)
        % What the controller needs for this vehicle, beside what it has. fits: within 1 %.
        rows = {};
        if ~isempty(out.problems), return, end
        for c = D.controller.calculators
            row = [D.controller.table.min(D.controller.table.name == c.param), D.controller.table.max(D.controller.table.name == c.param)];
            if isempty(row), extra = D.controller.extra(string({D.controller.extra.name}) == c.param); row = [extra.min, extra.max]; end
            value = min(max(str2double(sprintf("%.4g", c.compute(out))), row(1)), row(2));   % the nearest value that can be loaded
            rows{end + 1} = struct("label", c.label, "param", c.param, "now", S.gains.(c.param), "value", value, ...
                "fits", abs(value - S.gains.(c.param)) <= 0.01 * abs(value)); %#ok<AGROW>
        end
    end

    function text = lagNote()
        % A gain set made for another motor lag; the values that come from the vehicle do not count.
        text = "";
        own = string({D.controller.calculators.param});
        for set = D.controller.sets(~isnan([D.controller.sets.lag_s]))
            values = setup_set(D, "gains", set.label);
            names = setdiff(string(fieldnames(values))', own);
            if all(arrayfun(@(n) values.(n) == S.gains.(n), names)) && abs(set.lag_s - S.vehicle.lag_up_s) > 1e-9
                text = sprintf("""%s"" was made for motors with a lag of %.4g s. This vehicle has %.4g s.", set.label, set.lag_s, S.vehicle.lag_up_s);
            end
        end
    end

    function wind = windOf(p)
        % A line about the wind of the flight.
        e = p.environment;
        wind = "No wind";
        if any(e.wind_ned_m_s) || any(e.gust_ned_m_s) || e.level.wind ~= env.WindModel.steady
            wind = sprintf("Wind %.3g m/s", norm(e.wind_ned_m_s));
            if e.level.wind ~= env.WindModel.steady, wind = wind + ", with turbulence"; end
            if any(e.gust_ned_m_s), wind = wind + sprintf(", gust of %.3g m/s at %.3g s", norm(e.gust_ned_m_s), e.gust_start_s); end
            if p.propulsion.level.propeller == propulsion.PropellerModel.gzHover && p.body_aero_params.level.body_aero == aero.BodyAeroModel.none
                wind = wind + ". It does not act: propeller and body have no drag, see Model";
            end
        end
    end

    function d = describe()
        d.model = m;
        d.vehicle = rows(D.vehicle.table(:, ["name", "group", "label", "unit", "min", "max", "note"]));
        d.controller = D.controller.name;
        d.gains = rows(D.controller.table);
        for extra = D.controller.extra
            d.gains{end + 1} = struct("name", extra.name, "tab", "Vertical", "group", "Hover", "unit", "-", "min", extra.min, "max", extra.max, ...
                "increment", 0.01, "acts", "at once");
        end
        d.steps = num2cell(reshape(D.controller.steps, 1, []));
        d.parts = arrayfun(@(p) struct("part", p.part, "label", p.label, "text", {cellstr(p.text)}), D.parts, "UniformOutput", false);
        d.levelsets = {D.levelsets.label};
        d.flights = cellstr([string({first_flight_cases().name}), mission_names()]);
        d.mission = D.mission;
        d.beaufort = wind_presets().wind_presets.beaufort.mean_speed_m_s;
        d.defaults = struct("vehicle", D.defaults.vehicle, "gains", D.defaults.gains);
    end
end

function stopClock(clock)
    if isvalid(clock), stop(clock); delete(clock); end
end

function c = rows(t)
    c = num2cell(table2struct(t))';
end
