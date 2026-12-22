function [results, gates] = run_campaign(cases, workers)
%RUN_CAMPAIGN Run the cases of a scenario file and check them against the requirement limits (issue #99, ADR-0006 D56).
%   results = run_campaign() runs config/scenario/first_flight_cases.m. run_campaign(cases) takes a case array of the same
%   fields, or the name of another function in config/scenario/.
%   results: table, one row per case in the given order: name, runner (run_flight: the model, run_loop: starts in the air),
%     group, mass_factor, inertia_factor, seed, pass, failed (IDs of the missed limits), error, metrics (cell of structs,
%     eval.caseMetrics), wall_s, commit (with -dirty when the worktree has changes).
%   [results, gates] = ... adds one row per limit: name, id, metric, value, side, limit, unit, pass. The limits are the rows
%     of docs/requirements.csv with the gates_of name of the case.
%   Cases with the same structural parameters (runner, duration, mass, inertia, control loops, flight sequence) share a group
%   and run one after the other. No Fast Restart until gains and setpoints are tunable (#98): today it would ignore changes
%   (ADR-0006 D52). A case that names the case it varies must differ from it in exactly one field, and that field must
%   change the logged state; otherwise the row fails with "<field> moves no output".
%   A run that errors is a failed row, the others still run. Same cases, same table (but wall_s and metrics.run_time_s).
%   workers (optional): 1 runs in this session. Default: with Parallel Computing Toolbox, the size of the open pool, or as
%   many workers as the free memory holds (WorkerGib each); model cases go through parsim, the others through parfeval.
%   Error id: run_campaign:cases (repeated names, no limits, a wrong "varies").
    root = string(fileparts(fileparts(mfilename("fullpath"))));
    originalPath = path;
    restorePath = onCleanup(@() path(originalPath));
    folders = fullfile(root, ["", "src", "tools", "config", "config/vehicle", "config/alloc", "config/ctrl", ...
        "config/estimator", "config/profiles", "config/env", "config/power", "config/scenario"]);
    addpath(folders{:});
    if nargin < 1
        cases = "first_flight_cases";
    end
    if ~isstruct(cases)
        cases = feval(cases);
    end
    limits = readtable(fullfile(root, "docs", "requirements.csv"), "TextType", "string", "Delimiter", ",");
    varied = checkCases(cases, limits);
    n = numel(cases);

    configs = cell(1, n);
    runner = strings(n, 1);
    key = strings(n, 1);
    for k = 1:n
        [configs{k}, runner(k)] = case_config(cases(k));
        c = cases(k);
        key(k) = runner(k) + jsonencode({c.duration_s, c.mass_factor, c.inertia_factor, c.position_loop, c.sequence});
    end
    [~, ~, group] = unique(key, "stable");
    [~, order] = sort(group);   % stable: the given order inside a group

    model = "uav_first_flight";
    if any(runner == "run_flight") && ~bdIsLoaded(model)
        closer = onCleanup(@() closeModel(model));   % loaded by the first flight, kept until the last one is done
    end
    if nargin < 2
        workers = defaultWorkers(n);
    end
    if workers > 1
        runs = runParallel(cases, configs, runner, order, workers, folders);
    else
        runs = cell(1, n);
        for k = order'
            runs{k} = runCase(cases(k), configs{k}, runner(k));
        end
    end

    commit = currentCommit(root);
    results = table('Size', [n 12], 'VariableTypes', ["string", "string", "double", "double", "double", "double", "logical", ...
        "string", "string", "cell", "double", "string"], 'VariableNames', ["name", "runner", "group", "mass_factor", ...
        "inertia_factor", "seed", "pass", "failed", "error", "metrics", "wall_s", "commit"]);
    gates = table('Size', [0 8], 'VariableTypes', ["string", "string", "string", "double", "string", "double", "string", ...
        "logical"], 'VariableNames', ["name", "id", "metric", "value", "side", "limit", "unit", "pass"]);
    for k = 1:n
        c = cases(k);
        problem = runs{k}.error;
        if problem == "" && varied(k) ~= ""
            base = runs{[cases.name] == c.varies};
            if base.error ~= ""
                problem = "the case it varies has no result";
            elseif isequal(base.state, runs{k}.state)
                problem = varied(k) + " moves no output";
            end
        end
        rows = checkLimits(c, runs{k}.metrics, limits);
        gates = [gates; rows]; %#ok<AGROW>
        results(k, :) = {c.name, runner(k), group(k), c.mass_factor, c.inertia_factor, c.seed, ...
            problem == "" && all(rows.pass), strip(join(["", rows.id(~rows.pass)'], " ")), problem, {runs{k}.metrics}, ...
            runs{k}.wall_s, commit};
    end
end

function varied = checkCases(cases, limits)
    % The field in which each case differs from the case it varies ("" = none).
    names = [cases.name];
    if numel(unique(names)) ~= numel(cases) || any(names == "")
        error("run_campaign:cases", "every case needs its own name.");
    end
    known = split(join(limits.cases, " "));
    varied = strings(numel(cases), 1);
    for k = 1:numel(cases)
        c = cases(k);
        if c.gates_of ~= "" && ~ismember(c.gates_of, known)
            error("run_campaign:cases", "%s: no limits for %s in docs/requirements.csv.", c.name, c.gates_of);
        end
        if c.varies == ""
            continue
        end
        base = cases(names == c.varies);
        if isempty(base)
            error("run_campaign:cases", "%s varies %s, which is not in the campaign.", c.name, c.varies);
        end
        fields = setdiff(string(fieldnames(c)), ["name", "varies", "gates_of"]);
        different = fields(arrayfun(@(f) ~isequaln(c.(f), base.(f)), fields));
        if ~isscalar(different)
            error("run_campaign:cases", "%s must differ from %s in exactly one field, not in %d.", c.name, c.varies, numel(different));
        end
        varied(k) = different;
    end
end

function run = runCase(c, cfg, runner)
    clock = tic;
    try
        if runner == "run_flight"
            log = run_flight(cfg);
        else
            log = run_loop(cfg);
        end
        run = evaluate(c, cfg, log);
    catch ME
        run = failedRun(ME);
    end
    run.wall_s = toc(clock);
end

function run = evaluate(c, cfg, log)
    metrics = eval.caseMetrics(c, cfg, log, ground_contact_params().ground_contact_params, motor_params().motor_params);
    run = struct("metrics", metrics, "state", log.state(1:80:end, :), "error", "", "wall_s", NaN);   % 80 steps: 20 ms
end

function run = failedRun(ME)
    run = struct("metrics", struct(), "state", [], "error", string(ME.identifier) + ": " + string(ME.message), "wall_s", NaN);
end

function rows = checkLimits(c, metrics, limits)
    mine = limits(arrayfun(@(list) c.gates_of ~= "" && ismember(c.gates_of, split(list)), limits.cases), :);
    n = height(mine);
    value = NaN(n, 1);   % stays NaN, a missed limit, when the run gave no metric
    pass = false(n, 1);
    for k = 1:n
        if isfield(metrics, mine.metric(k))
            value(k) = metrics.(mine.metric(k));
        end
        switch mine.side(k)
            case "max"
                pass(k) = value(k) <= mine.limit(k);
            case "below"
                pass(k) = value(k) < mine.limit(k);
            case "min"
                pass(k) = value(k) >= mine.limit(k);
            otherwise
                error("run_campaign:cases", "%s: unknown side %s.", mine.id(k), mine.side(k));
        end
    end
    rows = table(repmat(string(c.name), n, 1), mine.id, mine.metric, value, mine.side, mine.limit, mine.unit, pass, ...
        'VariableNames', ["name", "id", "metric", "value", "side", "limit", "unit", "pass"]);
end

function runs = runParallel(cases, configs, runner, order, workers, folders)
    pool = gcp("nocreate");
    if isempty(pool)
        pool = parpool("Processes", workers);
        closer = onCleanup(@() delete(pool));
    end
    wait(parfevalOnAll(pool, @addpath, 0, folders{:}));
    runs = cell(1, numel(cases));

    loops = order(runner(order) == "run_loop")';
    for k = numel(loops):-1:1
        futures(k) = parfeval(pool, @runCase, 1, cases(loops(k)), configs{loops(k)}, runner(loops(k)));
    end
    flights = order(runner(order) == "run_flight")';
    inputs = Simulink.SimulationInput.empty();
    setup = cell(1, numel(cases));   % p and ic of each flight
    ready = [];
    for k = flights
        try
            [in, p, ic] = flight_input(configs{k});
            inputs(end + 1) = in; %#ok<AGROW>
            setup{k} = {p, ic};
            ready(end + 1) = k; %#ok<AGROW>
        catch ME
            runs{k} = failedRun(ME);
        end
    end
    if ~isempty(ready)
        file = get_param(inputs(1).ModelName, "FileName");
        out = parsim(inputs, "SetupFcn", @() load_system(file), "TransferBaseWorkspaceVariables", "off", ...
            "UseFastRestart", "off", "ShowProgress", "off");
        for j = 1:numel(ready)
            k = ready(j);
            try
                log = flight_log(out(j), setup{k}{:});
                timing = out(j).SimulationMetadata.TimingInfo;
                log.sim_time_s = timing.TotalElapsedWallTime;
                runs{k} = evaluate(cases(k), configs{k}, log);
                runs{k}.wall_s = timing.TotalElapsedWallTime;
            catch ME
                runs{k} = failedRun(ME);
            end
        end
    end
    for j = 1:numel(loops)
        runs{loops(j)} = fetchOutputs(futures(j));
    end
end

function workers = defaultWorkers(nCases)
    WorkerGib = 3;    % a MATLAB worker with the model loaded, estimate
    ReserveGib = 2;
    workers = 1;
    if nCases < 2 || ~canUseParallelPool()
        return
    end
    pool = gcp("nocreate");
    if ~isempty(pool)
        workers = pool.NumWorkers;
        return
    end
    free = 0;   % unknown outside Linux: stay in this session
    if isfile("/proc/meminfo")
        kib = regexp(fileread("/proc/meminfo"), 'MemAvailable:\s*(\d+)', "tokens", "once");
        if ~isempty(kib)
            free = str2double(kib{1}) / 2 ^ 20;
        end
    end
    workers = max(1, min([nCases, feature("numcores"), floor((free - ReserveGib) / WorkerGib)]));
end

function commit = currentCommit(root)
    commit = "unknown";
    [failed, text] = system(sprintf('git --no-pager -C "%s" rev-parse HEAD', root));
    if failed == 0
        commit = strip(string(text));
        [~, changes] = system(sprintf('git --no-pager -C "%s" status --porcelain', root));
        if strip(string(changes)) ~= ""
            commit = commit + "-dirty";
        end
    end
end

function closeModel(model)
    if bdIsLoaded(model)
        close_system(model, 0);
    end
end
