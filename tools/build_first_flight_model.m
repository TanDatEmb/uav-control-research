function file = build_first_flight_model(folder, schedule)
%BUILD_FIRST_FLIGHT_MODEL Build models/uav_first_flight.slx: the only source of the model (issue #56, Owner Q8).
%   file = build_first_flight_model() builds the model and returns models/uav_first_flight.slx. The committed file is
%   replaced only when the canonical dump of the build differs from it (a rebuild of an unchanged script leaves
%   `git status` clean, issue #108). The dump holds no positions: after a layout-only change delete the .slx first.
%   The committed .slx is a generated file for the GUI:
%   every change goes through this script and a rebuild, never a hand edit (AGENTS.md).
%   file = build_first_flight_model(folder) always builds into that folder (step 3 of tools/check.m compares the
%   canonical dump of such a build with the committed model, tools/repo_build_plan.m and tools/model_dump.m).
%   Needs the project open (bus types from model_data.sldd, ADR-0001 D7).
%
%   Fixed-step discrete, base 0.25 ms, SingleTasking (ADR-0001 D6 as amended by #56); the model has no continuous
%   states (RK4 lives in plant.rk4Step). Every block runs the same src/ function as tools/run_loop.m, in the same
%   order and with the same delays. Layers (ADR-0006 D43 to D47, #97): top level, one subsystem per rate group, blocks.
%   All subsystems are virtual, so they do not change the execution order, but for the Variant Subsystems of the swappable
%   parts (a row with a level, ADR-0006 D77, #152) and their choices.
%     scenario      mass_properties; g0: clock_g0, external_wrench_events (constant wrench plus events);
%                   g1: clock_g1, wind_noise (column of the noise table k.wind_white_noise).
%     vehicle       g0 0.25 ms: x_delay (state x_k), air_density, rotor_environment_step, battery (reads
%                   battery_current_total_a of the previous step from battery_current_delay), battery_current_sum, body_aero,
%                   rotor_group (esc,
%                   motor_electrical, motor_mechanical, propeller_aero, ground_effect, vortex_ring, imbalance, hub_wrench, telemetry: the stages of
%                   propulsion.rotorArrayStep plus its telemetry bus; rotor_speed_delay and
%                   rotor_torque_delay give motor and ESC L1 the values of the previous step), wrench_sum, rigid_body (plant.rk4Step with
%                   contact), and the wrench of the previous step (force_delay, torque_delay).
%                   g1 2 ms: truth_publisher (plant.truthBuses), wind (plant.windStep, held for the g0 steps).
%     flight_stack  g1 2 ms: estimator, mc_rate_control, control_allocator, output_stage; Unit Delays on
%                   actuator_outputs (the command delay), the saturation flags and the thrust setpoint.
%                   g2 4 ms: mc_att_control. g3 20 ms: flight_sequencer, takeoff, mc_pos_control, land_detector;
%                   land_delay (every reader sees vehicle_land_detected one 20 ms tick late).
%     dashboard     sliders on k and lamps at the top level, without lines (tools/dashboard_panel.m, D79).
%     logging       ends every logged signal; the logging itself is set at the port that produces the signal
%                   (the motor command as the rotors see it: at its Rate Transition in vehicle/g0).
%   The blocks come from models.firstFlightSchedule, which tools/run_loop.m executes; route draws the lines, the boundary
%   ports and the Rate Transitions from the signal names, so a new block is one row and no hand-placed line.
%   file = build_first_flight_model(folder, schedule) builds another schedule (tests).
%   Without a flight sequence (p.sequence false) the same blocks start in the air, as run_loop: flight_sequencer gives the
%   position timeline k.air and stays armed, takeoff reports flight, land_detector keeps its initial output, and with
%   p.position_loop false position_control passes on the attitude timeline. p is constant, so only one branch is compiled.
%   Rate crossings: fast to slow with data integrity and deterministic transfer (zero-order hold at the slow hit,
%   no delay); slow to fast with neither (zero-order hold, no delay: in SingleTasking the slow block runs first at a
%   shared hit). Automatic Rate Transition insertion is off. Parameters p (inlined), tunable values k and initial conditions ic (tunable) live in the model
%   workspace, filled by models.firstFlightSetup when the model loads; no literal in a Constant block or a
%   MATLAB Function body (ADR-0001 D7).
    root = fileparts(fileparts(mfilename("fullpath")));
    name = "uav_first_flight";
    if nargin < 1   % this branch only (issue #199): the default target is the frozen file
        error("build_first_flight_model:frozen", "models/uav_first_flight.slx is edited directly on this branch: give a folder.");
    end
    if nargin < 2
        schedule = models.firstFlightSchedule();
    end
    if nargin >= 1
        file = buildModel(root, folder, schedule);
        return
    end
    % Default target: build in a scratch folder and replace the committed file only when the canonical dump differs,
    % because every save writes different bytes (time stamps) and would dirty `git status` for an unchanged model (#108).
    file = fullfile(root, "models", name + ".slx");
    scratch = tempname;
    mkdir(scratch);
    cleanScratch = onCleanup(@() rmdir(scratch, "s"));
    built = buildModel(root, scratch, schedule);
    if isfile(file) && sameDump(built, file, name)
        return
    end
    if ~isfolder(fileparts(file))
        mkdir(fileparts(file));
    end
    copyfile(built, file);
end

function same = sameDump(built, committed, name)
    % True when both files have the same canonical dump (tools/model_dump.m). A committed file that cannot be loaded
    % or dumped counts as different, so the build replaces it. The model is closed again either way.
    same = false;
    try
        same = isequal(dumpOf(built, name), dumpOf(committed, name));
    catch ME
        warning("build_first_flight_model:committedUnreadable", "committed model not comparable, replacing it: %s", ...
            ME.message);
    end
end

function lines = dumpOf(file, name)
    if bdIsLoaded(name)
        close_system(name, 0);
    end
    load_system(file);
    closer = onCleanup(@() closeIfLoaded(name));
    lines = model_dump(name);
end

function closeIfLoaded(name)
    if bdIsLoaded(name)
        close_system(name, 0);
    end
end

function file = buildModel(root, folder, schedule)
    name = "uav_first_flight";
    if bdIsLoaded(name)
        close_system(name, 0);
    end
    if ~isfile(fullfile(root, "model_data.sldd"))
        error("build_first_flight_model:noDictionary", "model_data.sldd is missing: open the project (build_dictionary).");
    end
    file = fullfile(folder, name + ".slx");
    new_system(name);
    closer = onCleanup(@() close_system(name, 0));
    set_param(name, "DataDictionary", "model_data.sldd", "EnableAccessToBaseWorkspace", "off", ...
        "Solver", "FixedStepDiscrete", "SolverType", "Fixed-step", "FixedStep", "p.dt0", ...
        "StopTime", "p.n_steps * p.dt0", "EnableMultiTasking", "off", "AutoInsertRateTranBlk", "off", ...
        "DefaultParameterBehavior", "Inlined", "SignalLogging", "on", "SignalLoggingName", "logsout", ...
        "SaveOutput", "off", "SaveTime", "off", "SaveState", "off", "SaveFormat", "Dataset", ...
        "AlgebraicLoopMsg", "error", "UnconnectedInputMsg", "error", "UnconnectedOutputMsg", "error", ...
        "UnconnectedLineMsg", "error", "MultiTaskRateTransMsg", "error", "SingleTaskRateTransMsg", "error", ...
        "UnitsInconsistencyMsg", "warning");
    % Overlays (ADR-0006 D78 rules 4 and 5): colour means rate; port types show the bus name; units shown.
    set_param(name, "SampleTimeColors", "on", "SampleTimeAnnotations", "off", "ShowPortDataTypes", "on", ...
        "PortDataTypeDisplayFormat", "AliasTypeOnly", "ShowPortUnits", "on", "ShowLineDimensions", "off", ...
        "ShowStorageClass", "off", "ShowDesignRanges", "off", "ShowAllPropagatedSignalLabels", "off");
    workspace = get_param(name, "ModelWorkspace");
    workspace.DataSource = "MATLAB Code";
    workspace.MATLABCode = char(join(["[p, ic, ~, k] = models.firstFlightSetup();   % p inlined, ic and k tunable (ADR-0006 D52)"; ...
        "ic = models.tunableIc(ic);"; "k = models.tunable(k);"], newline));
    workspace.reload();

    % Blocks: one row per block with its place (top level, rate group, group), inputs and outputs by signal name.
    % route() creates every port, line and Rate Transition from these names.
    signals = dictionary(string.empty, struct("scope", {}, "source", {}, "constant", {}, "type", {}));
    m = struct("name", name, "signals", signals, "made", containers.Map("KeyType", "char", "ValueType", "char"));
    readers = cell(0, 3);   % scope, block, input signals
    periods = dictionary(["g0", "g1", "g2", "g3"], ["0.25 ms", "2 ms", "4 ms", "20 ms"]);
    for row = schedule([schedule.inModel])
        assert(row.enabled == "", row.block + ": the model builds every row, so a row of the model has a fallback instead");
        path = scopePath(m, row.scope) + "/" + row.block;
        group = rateGroup(row.scope);
        period = "p.dt" + extractAfter(group, "g");
        switch row.kind
            case "constant"
                add_block("simulink/Sources/Constant", path, "Value", row.call, "OutDataTypeStr", row.outputs(1, 2), ...
                    "SampleTime", "inf");
            case "clock"
                add_block("simulink/Sources/Digital Clock", path, "SampleTime", period);
            case "delay"
                add_block("simulink/Discrete/Unit Delay", path, "InitialCondition", row.call, "SampleTime", period);
            case "function"
                if row.level == ""
                    addFunction(path, period, row);
                    describe(path, [row.icon, periods(group)]);
                else
                    addSwappable(path, period, row, periods(group));
                end
        end
        readers(end + 1, :) = {row.scope, row.block, extractBefore(row.inputs + ":", ":")}; %#ok<AGROW>
        for q = 1:size(row.outputs, 1)
            signal = row.outputs(q, 1);
            assert(~isKey(m.signals, signal), "two blocks produce " + signal);
            m.signals(signal) = struct("scope", row.scope, "source", row.block + "/" + q, ...
                "constant", row.kind == "constant", "type", row.outputs(q, 2));
        end
    end

    % Lines: every input of every block, then every logged signal to the logging block ------------------------------------
    for r = 1:size(readers, 1)
        for k = 1:numel(readers{r, 3})
            connect(m, readers{r, 1}, readers{r, 3}(k), readers{r, 2} + "/" + k);
        end
    end
    % Logged signals: logged name = line name (D78 rule 7).
    logged = ["x_k", "rotor_environment", "rotor_wrench", "rotor_telemetry", "force_frd_n", "torque_frd_nm", ...
        "power_bus", "state_of_charge", "mass_properties", "external_wrench", "vehicle_local_position", "vehicle_attitude", ...
        "vehicle_angular_velocity", "vehicle_acceleration", "in_contact", "torque_sp", "thrust_sp", "control", ...
        "torque_setpoint_achieved", "unallocated_torque", "actuator_motors", "actuator_outputs", "rate_landed", ...
        "sequence_taken_off", "sequence_disarmed", "rates_sp", "trajectory_setpoint", "actuator_armed", ...
        "takeoff_status", "vehicle_attitude_setpoint", "vel_sp", "vehicle_land_detected"];
    for signal = logged
        toLogging(m, signal);
    end

    % Names at the producer's output port, then logging there (ADR-0006 D78) ----------------------------------------------
    for signal = keys(m.signals)'
        nameLine(m, signal);
    end
    for signal = logged
        s = m.signals(signal);
        logPort(outport(m, s.scope, s.source), signal);
    end
    % One copy is logged too: the command that the rotors use at each G0 step (one G1 tick late), which run_loop logs.
    logPort(outport(m, "vehicle/g0", "rt_actuator_outputs_prev_g0/1"), "actuator_outputs_prev_g0");
    showPropagatedNames(name);

    for scope = [subsystems(name), name]
        Simulink.BlockDiagram.arrangeSystem(scope);
    end
    addAreas(name, periods);
    dashboard_panel(name);
    save_system(name, file);
end

function path = scopePath(m, scope)
    % Path of a scope ("vehicle/g0/rotor_group"); its virtual subsystems are created on first use.
    path = m.name;
    if scope == "", return, end
    for part = split(scope, "/")'
        path = path + "/" + part;
        if getSimulinkBlockHandle(path) == -1
            add_block("built-in/SubSystem", path, "TreatAsAtomicUnit", "off");
        end
    end
end

function group = rateGroup(scope)
    % "g0" to "g3" of a scope inside a rate group, "" above it.
    parts = split(scope, "/");
    group = "";
    if numel(parts) >= 2, group = parts(2); end
end

function source = route(m, signal, scope)
    % The block port ("block/1") that carries the signal inside scope. Missing boundary ports, lines and the Rate
    % Transition at the inport of the receiving rate group are created on the way, once per signal and scope.
    key = signal + "@" + scope;
    if isKey(m.made, key)
        source = string(m.made(key));
        return
    end
    s = m.signals(signal);
    path = scopePath(m, scope);
    if s.scope == scope
        source = s.source;
    elseif scope == "" || startsWith(s.scope, scope + "/")   % produced further down: an output port of the child
        below = s.scope;
        if scope ~= "", below = extractAfter(s.scope, scope + "/"); end
        child = extractBefore(below + "/", "/");
        childScope = strip(scope + "/" + child, "left", "/");
        inner = route(m, signal, childScope);
        block = addPort(scopePath(m, childScope), "Out", signal, s.type);
        add_line(scopePath(m, childScope), inner, block + "/1", "autorouting", "smart");
        source = child + "/" + get_param(scopePath(m, childScope) + "/" + block, "Port");
    else                                                      % produced outside: an input port of this scope
        parts = split(scope, "/");
        parent = join([parts(1:end - 1); ""], "/");
        parent = strip(parent, "right", "/");
        outer = route(m, signal, parent);
        block = addPort(path, "In", signal, s.type);
        add_line(scopePath(m, parent), outer, parts(end) + "/" + get_param(path + "/" + block, "Port"), "autorouting", "smart");
        source = block + "/1";
        group = rateGroup(scope);
        if numel(parts) == 2 && ~s.constant && group ~= rateGroup(s.scope)
            transition = "rt_" + signal + "_" + group;
            rateTransition(path + "/" + transition, rateGroup(s.scope), group);
            add_line(path, source, transition + "/1", "autorouting", "smart");
            source = transition + "/1";
            ports = get_param(path + "/" + transition, "PortHandles");
            set_param(ports.Outport, "Name", signal + "_" + group);
        end
    end
    m.made(key) = char(source);
end

function block = addPort(path, direction, signal, type)
    % Bus lines cross a boundary through bus element ports, other lines through Inport and Outport (ADR-0006 D78).
    if startsWith(type, "Bus: ")
        block = signal + "_" + lower(direction);
        port = signal;
        if getSimulinkBlockHandle(path + "/" + signal) > 0, port = signal + "_port"; end   % a block and a port cannot share a name
        add_block("simulink/Ports & Subsystems/" + direction + " Bus Element", path + "/" + block, "CreateNewPort", "on", ...
            "PortName", port, "Element", "");
    else
        block = signal;
        add_block("built-in/" + direction + "port", path + "/" + block);
    end
end

function connect(m, scope, signal, destination)
    add_line(scopePath(m, scope), route(m, signal, scope), destination, "autorouting", "smart");
end

function toLogging(m, signal)
    % One element of the <top level>_log bus, ended in the logging block.
    s = m.signals(signal);
    top = extractBefore(s.scope + "/", "/");
    port = top + "_log";
    source = route(m, signal, top);
    first = ~isKey(m.made, port);
    for side = ["Out", "In"]
        path = scopePath(m, top);
        if side == "In", path = scopePath(m, "logging"); end
        block = path + "/" + side + "_" + port + "_" + signal;
        if first
            add_block("simulink/Ports & Subsystems/" + side + " Bus Element", block, "CreateNewPort", "on", ...
                "PortName", port, "Element", signal);
        else
            model = path + "/" + side + "_" + port + "_" + m.made(port);
            add_block(model, block, "Element", signal);
        end
    end
    add_line(m.name + "/" + top, source, "Out_" + port + "_" + signal + "/1", "autorouting", "smart");
    add_block("simulink/Sinks/Terminator", m.name + "/logging/end_" + signal);
    add_line(m.name + "/logging", "In_" + port + "_" + signal + "/1", "end_" + signal + "/1", "autorouting", "smart");
    if first
        m.made(port) = char(signal);
        out = get_param(m.name + "/" + top + "/Out_" + port + "_" + signal, "Port");
        in = get_param(m.name + "/logging/In_" + port + "_" + signal, "Port");
        line = add_line(m.name, top + "/" + out, "logging/" + in, "autorouting", "smart");
        set_param(line, "Name", port);
    end
end

function port = outport(m, scope, source)
    parts = split(source, "/");
    ports = get_param(scopePath(m, scope) + "/" + parts(1), "PortHandles");
    port = ports.Outport(str2double(parts(2)));
end

function nameLine(m, signal)
    % A line that is not a bus takes its unit and description from the signal object of the same name (D78 rule 6).
    assert(isempty(regexp(signal, "_g[0-3]$", "once")), signal + ": _g0 to _g3 mark Rate Transition copies");
    s = m.signals(signal);
    port = outport(m, s.scope, s.source);
    set_param(port, "Name", signal);
    if ~startsWith(s.type, "Bus: ") && ~endsWith(signal, "_prev")
        set_param(port, "MustResolveToSignalObject", "on");
    end
end

function scopes = subsystems(name)
    % Variant Subsystems and their choices, inactive ones too, come with the others.
    scopes = reshape(string(find_system(name, "MatchFilter", @Simulink.match.allVariants, "BlockType", "SubSystem", ...
        "SFBlockType", "NONE")), 1, []);
end

function showPropagatedNames(name)
    % Downstream of a subsystem or of an input port the producer's name shows as <name>; it is not typed again.
    ports = string(find_system(name, "LookUnderMasks", "none", "MatchFilter", @Simulink.match.allVariants, ...
        "BlockType", "Inport"));
    for block = [subsystems(name), reshape(ports, 1, [])]
        for port = reshape(get_param(block, "PortHandles").Outport, 1, [])
            if string(get_param(port, "Name")) == "" && get_param(port, "Line") ~= -1   % a variant choice has no lines
                set_param(port, "ShowPropagatedSignals", "on");
            end
        end
    end
end

function addAreas(name, periods)
    % One light-grey area per rate group, titled with group and period (D78 rule 4).
    for scope = subsystems(name)
        group = string(get_param(scope, "Name"));
        if ~isKey(periods, group), continue, end
        box = get_param(scope, "Position");
        margin = [30 40 30 40];   % left, top, right, bottom; smaller where another block is near
        others = setdiff(string(find_system(get_param(scope, "Parent"), "SearchDepth", 1, ...
            "MatchFilter", @Simulink.match.allVariants, "Type", "Block")), ...
            [scope, string(get_param(scope, "Parent"))]);
        for other = reshape(others, 1, [])
            p = get_param(other, "Position");
            gap = [box(1) - p(3), box(2) - p(4), p(1) - box(3), p(2) - box(4)];
            [widest, side] = max(gap);   % the side on which the other block lies
            margin(side) = min(margin(side), floor(widest / 2));
        end
        add_block("built-in/Area", get_param(scope, "Parent") + "/" + upper(group) + " " + periods(group), ...
            "Position", box + margin .* [-1 -1 1 1], "ForegroundColor", "gray", "BackgroundColor", "[0.94, 0.94, 0.94]");
    end
end

function describe(path, text)
    % Block icon: what the step does, the parameter that selects its level, and its rate. No dialog, so a double-click
    % still opens the code.
    mask = Simulink.Mask.create(path);
    mask.Display = char("disp('" + join(text, "\n") + "')");
    mask.IconOpaque = "opaque-with-ports";
end

function logPort(port, name)
    set_param(port, "DataLogging", "on", "DataLoggingNameMode", "Custom", "DataLoggingName", name);
end

function rateTransition(path, from, to)
    % Fast to slow (to a higher group number): zero-order hold at the slow hit, no delay (data integrity and
    % deterministic transfer on). Slow to fast: zero-order hold, no delay, because in SingleTasking the slow block runs
    % first at a shared hit; with data integrity on it would add one slow period (measured, tests/modelEquivalenceTest.m).
    % X0 is never read: the destination's first hit is at t = 0 with the source's.
    assert(all(ismember([from, to], ["g0", "g1", "g2", "g3"])), path + ": both ends need a rate group");
    setting = "off";
    if double(extractAfter(to, "g")) > double(extractAfter(from, "g")), setting = "on"; end
    add_block("simulink/Signal Attributes/Rate Transition", path, "Integrity", setting, "Deterministic", setting, ...
        "X0", "0", "OutPortSampleTime", "p.dt" + extractAfter(to, "g"));
end

function script = functionScript(row, preamble)
    % Code of a MATLAB Function block: its state and the call of the schedule row.
    inputs = extractBefore(row.inputs + ":", ":");
    outputs = row.outputs(:, 1)';
    if isscalar(outputs), left = outputs; else, left = "[" + join(outputs, ", ") + "]"; end
    call = left + " = " + row.call + ";";
    script = "function " + left + " = " + row.block + "_block(" + join(inputs, ", ") + ")";
    if row.state ~= ""
        call = "[" + join([outputs, "s"], ", ") + "] = " + row.call + ";";
        call = ["if isempty(s)"; "    s = ic." + row.state + ";"; "end"; call];
        script(end + 1, 1) = "persistent s";
    end
    if row.condition ~= ""
        call = ["if p." + row.condition; "    " + call; "else"; "    " + left + " = " + row.fallback + ";"; "end"];
    end
    script = [script; preamble; call; "end"];
end

function addSwappable(path, sampleTime, row, period)
    % Variant Subsystem with one choice per level of the row (ADR-0006 D77). Each choice runs the call of the row with its
    % own level, a constant in the block: p.<owner> is copied to p_<owner> and the level set there.
    parts = split(row.level, ".");
    owner = parts(1);
    part = parts(end);
    default = variant_sets().x500_L0.(part);
    inputs = extractBefore(row.inputs + ":", ":");
    outputs = row.outputs(:, 1)';
    members = reshape(string(enumeration(default)), 1, []);
    variant_subsystem(path, inputs, outputs, [members; "variant_" + part + "_" + members]');
    choice = row;
    for field = ["call", "fallback"]
        choice.(field) = regexprep(row.(field), "(?<![\w.])p\." + owner + "(?!\w)", "p_" + owner);
    end
    assert(choice.call ~= row.call, row.block + ": the call does not read p." + owner);
    assert(isempty(regexp(row.call + " " + row.fallback, "(?<![\w.])p(?![\w.])", "once")) && ~contains(row.condition, "."), ...
        row.block + ": the whole p would carry the level of p, not of the choice");
    assert(~ismember("p_" + owner, [inputs, outputs]), row.block + ": a signal is named p_" + owner);
    for member = members
        inner = path + "/" + member;
        block = row.block + "_step";
        addFunction(inner + "/" + block, sampleTime, choice, ["p_" + owner + " = p." + owner + ";"; ...
            "p_" + row.level + " = " + class(default) + "." + member + ";"]);
        describe(inner + "/" + block, [row.icon, "level: " + member, period]);
        for q = 1:numel(inputs)
            add_line(inner, inputs(q) + "/1", block + "/" + q, "autorouting", "smart");
        end
        for q = 1:numel(outputs)
            line = add_line(inner, block + "/" + q, outputs(q) + "/1", "autorouting", "smart");
            set_param(line, "Name", outputs(q));   % the signal object belongs to the Variant Subsystem output (D78)
        end
    end
end

function addFunction(path, sampleTime, row, preamble)
    % MATLAB Function block: inputs inherit their type; outputs [name, type] ("" inherits); parameters p (non-tunable: a
    % constant in the generated code), k and ic (tunable, ADR-0006 D52). preamble: code before the call.
    if nargin < 4, preamble = strings(0, 1); end
    add_block("simulink/User-Defined Functions/MATLAB Function", path);
    chart = sfroot().find("-isa", "Stateflow.EMChart", "Path", char(path));
    chart.Script = char(join(functionScript(row, preamble), newline));
    chart.ChartUpdate = "DISCRETE";
    chart.SampleTime = char(sampleTime);
    inputs = row.inputs;
    outputs = row.outputs;
    for k = 1:size(outputs, 1)
        if outputs(k, 2) ~= ""
            d = chart.find("-isa", "Stateflow.Data", "Scope", "Output", "Name", char(outputs(k, 1)));
            d.DataType = char(outputs(k, 2));
        end
    end
    parameters = "p";
    if row.state ~= "" || contains(row.call + row.fallback, "ic.")
        parameters(end + 1) = "ic";
    end
    if ~isempty(regexp(row.call + " " + row.fallback, "(?<![\w.])k(?!\w)", "once"))
        parameters(end + 1) = "k";
    end
    for name = parameters
        d = chart.find("-isa", "Stateflow.Data", "Name", char(name));
        if isempty(d)
            d = Stateflow.Data(chart);
            d.Name = char(name);
        end
        d.Scope = "Parameter";
        d.Tunable = name ~= "p";
    end
    assert(numel(chart.find("-isa", "Stateflow.Data", "Scope", "Input")) == numel(inputs), "inputs of " + path);
    ports = max(numel(inputs), size(outputs, 1));
    set_param(path, "Position", [0 0 380 max(60, 30 * ports)]);   % room for the port names (layout only)
    for k = 1:numel(inputs)   % "name:type" sets the type of an input
        parts = split(inputs(k), ":");
        if numel(parts) == 2
            d = chart.find("-isa", "Stateflow.Data", "Scope", "Input", "Name", char(parts(1)));
            d.DataType = char(parts(2));
        end
    end
end
