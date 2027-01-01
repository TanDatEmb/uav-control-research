function flight = latest_flight()
%LATEST_FLIGHT The flight that was flown last, however it was started (issue #358).
%   flight = latest_flight() looks at the two places a flight is left in the base workspace: the result out of the Run button
%   (Simulink.SimulationOutput) and last_flight of the project shortcuts (tools/fly_case.m). The one that ended later wins.
%   flight is [] when there is none. The fields:
%     name          case name for a shortcut flight, "run" for one of the Run button;
%     source        "run" or "shortcut";
%     time          when the flight ended;
%     log           the log of tools/run_flight.m;
%     p_rotor       rotor geometry for viz.replay3d;
%     p, k          what the flight was flown with (p.n_steps counts the steps of the log: a run stopped early is shorter).
%                   k is as at the start of the run. [] for a last_flight of an older version without them;
%     hover_thrust  the set value MPC_THR_HOVER of the flight, NaN when it is not known (a run whose parameters were not noted
%                   by tools/flown_parameters.m, or an older last_flight). p and k of such a run are the present ones, with the
%                   warning flown_parameters:unknown.
%   Error ids: latest_flight:tooShort (a run under 0.1 s), latest_flight:model (the model of the run is not open);
%   run_flight:sim (the newest run failed).
    flight = [];
    run = fetch("out");
    shortcut = fetch("last_flight");
    if ~isa(run, "Simulink.SimulationOutput") || ~isscalar(run), run = []; end
    if ~isstruct(shortcut) || ~isscalar(shortcut) || ~all(isfield(shortcut, ["log", "p_rotor"])), shortcut = []; end
    if isempty(run) && isempty(shortcut), return, end
    runTime = NaT; shortcutTime = NaT;
    if ~isempty(run), runTime = endOf(run); end
    if ~isempty(shortcut) && isfield(shortcut, "time") && isdatetime(shortcut.time) && isscalar(shortcut.time) && isempty(shortcut.time.TimeZone)
        shortcutTime = dateshift(shortcut.time, "start", "second");   % the run has whole seconds only: a tie goes to the shortcut
    end
    % A run without a time (it failed before it started) counts as the oldest, a flight of a shortcut without one as older than any run.
    if isempty(shortcut) || (~isempty(run) && ~isnat(runTime) && (isnat(shortcutTime) || runTime > shortcutTime))
        flight = fromRun(run, runTime);
    else
        flight = fromShortcut(shortcut, shortcutTime);
    end
end

function value = fetch(name)
    value = [];
    if evalin("base", "exist('" + name + "', 'var')") == 1, value = evalin("base", name); end
end

function time = endOf(out)
    time = NaT;
    try
        time = datetime(out.SimulationMetadata.TimingInfo.WallClockTimestampStop, "InputFormat", "yyyy-MM-dd HH:mm:ss");
    catch
    end
end

function flight = fromRun(out, time)
    % The Stop button ends a run early: then it has fewer steps than p.n_steps.
    m = string(out.SimulationMetadata.ModelInfo.ModelName);
    p = struct(); k = struct(); known = false;
    if isempty(out.ErrorMessage)   % flight_log reports a failed run
        if ~bdIsLoaded(m)
            error("latest_flight:model", "Open the model %s: its flight needs the parameters noted there.", m);
        end
        [p, k, known] = flown_parameters(m, out);
        steps = out.logsout.get("x_k").Values.Time;
        if steps(end) < 0.1
            error("latest_flight:tooShort", "The flight ended after %.3f s: too short to show.", steps(end));
        end
        p.n_steps = numel(steps) - 1;
    end
    start = struct("rotor_telemetry", struct("rotor_speed_rad_s", nan(12, 1)));   % the initial speed is not shown
    log = flight_log(out, p, start);
    flight = struct("name", "run", "source", "run", "time", time, "log", log, "p_rotor", p.rotor, "p", p, "k", k, ...
        "hover_thrust", hover(k, known));
end

function flight = fromShortcut(last, time)
    p = []; k = []; name = "";
    if isfield(last, "p"), p = last.p; end
    if isfield(last, "k"), k = last.k; end
    if isfield(last, "name"), name = string(last.name); end
    flight = struct("name", name, "source", "shortcut", "time", time, "log", last.log, "p_rotor", last.p_rotor, "p", p, "k", k, ...
        "hover_thrust", hover(k, ~isempty(k)));
end

function value = hover(k, known)
    value = NaN;
    if known && isstruct(k) && isfield(k, "gains") && isfield(k.gains, "MPC_THR_HOVER"), value = double(k.gains.MPC_THR_HOVER); end
end
