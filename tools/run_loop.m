function [log, events] = run_loop(cfg, schedule)
%RUN_LOOP MATLAB loop harness: plant, motors, estimator, controllers, allocation and output stage, no Simulink.
%   log = run_loop(cfg) executes models.firstFlightSchedule, the table that the model is built from: every row whose rate
%   group hits at the step, in row order, delays first (ADR-0006 D48). Rates: G0 0.25 ms plant and rotors, G1 2 ms
%   estimator, rate control, allocation and output (its command acts one tick later), G2 4 ms attitude control
%   (cfg.attitude_control true), G3 20 ms flight sequence, takeoff, hover thrust estimator, position
%   control and land detector (cfg.position_control true). A slower block runs before the faster ones that read it, on the
%   estimate of the same instant. The hover thrust is MPC_THR_HOVER until the first valid estimate. Without a flight
%   sequence: in flight (takeoff state 5, no ground contact flags). With cfg.flight_sequence the land detector output is used
%   from the next 20 ms tick by all its readers, the rate control included; it reads the thrust of the latest G1 tick.
%   run_loop(cfg, schedule) executes another table (tests). Without a flight sequence the log fields takeoff_state and
%   in_contact stay 0 and false; ground contact acts in every run. Error ids: run_loop:order (a row reads a later row),
%   run_loop:writer (two rows make one signal).
%   With position control off, the attitude setpoint, the rate setpoint (when attitude control is off) and the normalised
%   thrust come from cfg. Init functions are the model's (spec D8); nothing is persistent, so the same cfg gives a
%   bit-identical log (AGENTS.md rule 9).
%   Needs src, config/vehicle, config/alloc, config/ctrl, config/estimator, config/profiles, config/env and config/power on
%   the path. Parameters and initial conditions come from models.loopSetup.
%   cfg fields: duration_s (s, a multiple of 0.002), initial_state (13x1 [pos NED; vel; q wxyz; rates FRD]),
%   thrust_sp (3x1 normalised, FRD, hover is [0; 0; -MPC_THR_HOVER]); optional profile ("x500_corrected" or
%   "px4_v1_18_sitl", default x500_corrected), rates_sp_rad_s (3x1, default 0, used when attitude_control is false),
%   attitude_control (logical, default false), attitude_sp_times_s (1xK ascending, first 0) and attitude_sp_q (4xK unit
%   quaternions, FRD to NED; the setpoint at time t is the column of the last time <= t; default one identity column),
%   yawspeed_ff_rad_s (default 0), position_control (logical, default false, needs attitude_control): then position_sp
%   (3xK, m NED) with position_sp_times_s (1xK ascending, first 0; default 0) and yaw_sp (rad, default 0) drive the loop
%   and the attitude setpoint, thrust and yaw rate feed-forward come from the position controller (thrust_sp of cfg then
%   only sets the initial rotor speed).
%   external_wrench (optional, ExternalWrench struct: force_frd_n 3x1 N and torque_frd_nm 3x1 N m, FRD at the body origin,
%   constant over the run; default zero) is added by plant.wrenchSum at every G0 step.
%   external_wrench_events (optional struct array, default none): start_s and
%   duration_s (s, positive multiples of 0.25 ms), force_frd_n (3x1 N) and torque_frd_nm (3x1 N m), FRD at the body
%   origin. Each event adds its wrench to external_wrench at the G0 steps from start_s up to, not including, start_s +
%   duration_s; events may overlap and must end within the run.
%   mass_factor and inertia_factor (optional, default 1): the true mass and inertia over the nominal ones of
%   config/vehicle (MassProperties bus, ADR-0006 D57); controllers, allocator and estimator keep the nominal values.
%   environment (optional, default config/env/environment_params.m): a struct with the same fields, for another atmosphere
%   level, wind or altitude of the NED origin.
%   seed (optional, integer in [0, 2^32)): seed of the wind turbulence, default the seed of
%   flight_sequence; needed at wind level dryden.
%   initial_state_of_charge (optional, 0 to 1, default config/power/battery_params.m): state of charge at t = 0; it changes
%   the bus voltage from battery level rint on and is held at idealSource.
%   motor_params, command_delay_s (optional): the motor file of config/vehicle and the delay of the speed command to the ESC, see
%   models.loopSetup.
%   motor_tilt_deg, motor_tilt_error_deg (optional, default 0): tilt of the motors and its mounting error, see models.loopSetup.
%   gains (optional struct): PX4 parameters by name (config/ctrl/px4_default_gains.m or MPC_THR_HOVER) with another value.
%   flight_sequence (scenario struct, config/scenario_first_flight.m; needs position_control): the loop starts disarmed on
%   the ground (initial_state from plant.groundRestState), the sequencer replaces position_sp and yaw_sp, the ground contact
%   of config/vehicle acts on the plant and on the truth acceleration, a disarmed vehicle has stopped rotors and a zero rate
%   integrator (the yaw torque filter is kept), and the rate integrator is frozen while maybe landed or landed. Without it
%   the loop is in the air.
%   mission (optional, in place of flight_sequence; struct with arm_time_s and segments, see ctrl.missionTable and
%   config/scenario/mission_step_responses.m): the same start on the ground, setpoints from ctrl.missionSetpoint.
%   log fields at 4 kHz, N + 1 rows from t = 0 (G1 values held between ticks): time_s, state (13 columns),
%   rotor_speed_rad_s (4), motor_cmd_rad_s (4, applied command), rates_sp (3), torque_sp (3), control (4, allocator
%   output; actuator_motors is NaN when disarmed),
%   torque_setpoint_achieved (logical), unallocated_torque (3), vel_sp (3, m/s NED, 0 without position control),
%   thrust_sp (3, normalised FRD, the thrust given to the allocator), takeoff_state (uint8, 0 without a flight sequence),
%   armed, ground_contact, maybe_landed, landed, in_contact (logical; in_contact is the plant's contact force, updated at G1).
%   [log, events] = run_loop(cfg) also returns the discrete events the model is checked against, at 4 kHz like log
%   (all false or 0 without a flight sequence): rate_landed (the landed flag the rate control used, logical),
%   sequence_setpoint (6: position and velocity of the latest trajectory setpoint of ctrl.flightSequencer, m and m/s
%   NED, NaN where unset), sequence_taken_off and sequence_disarmed (its state taken_off and disarm.state, logical).
%   Error id: loop:config.
    if nargin < 2
        schedule = models.firstFlightSchedule();
    end
    [p, ic, ~, tunable] = models.loopSetup(cfg);   % parameters, initial conditions and cfg defaults, shared with the model
    nSteps = p.n_steps;
    dt0 = p.dt0;
    nRotor = p.n_rotor;
    [run, v, at] = compile(schedule, p, ic, tunable);

    log = struct("time_s", (0:nSteps)' * dt0, "state", zeros(nSteps + 1, 13), "rotor_speed_rad_s", zeros(nSteps + 1, 4), ...
        "motor_cmd_rad_s", zeros(nSteps + 1, 4), "rates_sp", zeros(nSteps + 1, 3), "torque_sp", zeros(nSteps + 1, 3), "control", zeros(nSteps + 1, 4), ...
        "torque_setpoint_achieved", false(nSteps + 1, 1), "unallocated_torque", zeros(nSteps + 1, 3), ...
        "vel_sp", zeros(nSteps + 1, 3), "thrust_sp", zeros(nSteps + 1, 3), "takeoff_state", zeros(nSteps + 1, 1, "uint8"), ...
        "armed", false(nSteps + 1, 1), "ground_contact", false(nSteps + 1, 1), "maybe_landed", false(nSteps + 1, 1), ...
        "landed", false(nSteps + 1, 1), "in_contact", false(nSteps + 1, 1));
    wantEvents = nargout > 1;
    if wantEvents
        events = struct("rate_landed", false(nSteps + 1, 1), "sequence_setpoint", zeros(nSteps + 1, 6), ...
            "sequence_taken_off", false(nSteps + 1, 1), "sequence_disarmed", false(nSteps + 1, 1));
    end

    % Local copies and a separate branch for rows with one output, for speed (ADR-0006 D48: at most 1.2x the old loop).
    state = run.state;
    call = run.call;
    out = run.out;
    one = run.one;
    hasState = run.hasState;
    isClock = run.isClock;
    fast = run.fast;
    slow = run.slow;
    due = run.due;
    cycle = run.cycle;
    delayIn = cellfun(@(r) [run.in{r}], run.delays, "UniformOutput", false);
    delayOut = cellfun(@(r) [run.out{r}], run.delays, "UniformOutput", false);
    iState = at.x_k;
    iTelemetry = at.rotor_telemetry;
    for k = 0:nSteps
        group = due(mod(k, cycle) + 1);
        if k > 0   % at the first hit a delay gives its initial value
            v(delayOut{group}) = v(delayIn{group});
        end
        for r = slow{group}   % G1 to G3
            if one(r)
                v{out{r}} = call{r}(v);
            elseif hasState(r)
                [v{out{r}}, state{r}] = call{r}(v, state{r});
            elseif isClock(r)
                v{out{r}} = k * dt0;
            else
                [v{out{r}}] = call{r}(v);
            end
        end
        log.state(k + 1, :) = v{iState}';
        log.rotor_speed_rad_s(k + 1, :) = v{iTelemetry}.rotor_speed_rad_s(1:nRotor)';
        if mod(k, p.steps_per_tick) == 0   % the other logged signals change only at a G1 hit; hold() fills the steps between
            log.motor_cmd_rad_s(k + 1, :) = v{at.actuator_outputs_prev}.output(1:nRotor)';
            log.rates_sp(k + 1, :) = v{at.rates_sp}';
            log.torque_sp(k + 1, :) = v{at.torque_sp}';
            log.control(k + 1, :) = v{at.control}';
            log.torque_setpoint_achieved(k + 1) = v{at.torque_setpoint_achieved};
            log.unallocated_torque(k + 1, :) = v{at.unallocated_torque}';
            log.vel_sp(k + 1, :) = v{at.vel_sp}';
            log.thrust_sp(k + 1, :) = v{at.thrust_sp}';
            log.armed(k + 1) = v{at.actuator_armed}.armed;
            landed = v{at.vehicle_land_detected};
            log.ground_contact(k + 1) = landed.ground_contact;
            log.maybe_landed(k + 1) = landed.maybe_landed;
            log.landed(k + 1) = landed.landed;
            if p.sequence
                log.takeoff_state(k + 1) = v{at.takeoff_status}.takeoff_state;
                log.in_contact(k + 1) = v{at.in_contact};
            end
            if wantEvents
                events.rate_landed(k + 1) = v{at.rate_landed};
                if p.sequence
                    trajectory = v{at.trajectory_setpoint};
                    events.sequence_setpoint(k + 1, :) = [trajectory.position', trajectory.velocity'];
                    events.sequence_taken_off(k + 1) = v{at.sequence_taken_off};
                    events.sequence_disarmed(k + 1) = v{at.sequence_disarmed};
                end
            end
        end
        if k < nSteps
            for r = fast   % G0: from the start-of-step state x_k to x_next
                if one(r)
                    v{out{r}} = call{r}(v);
                elseif hasState(r)
                    [v{out{r}}, state{r}] = call{r}(v, state{r});
                elseif isClock(r)
                    v{out{r}} = k * dt0;
                else
                    [v{out{r}}] = call{r}(v);
                end
            end
        end
    end
    log = hold(log, ["time_s", "state", "rotor_speed_rad_s"], p.steps_per_tick);
    if wantEvents
        events = hold(events, strings(1, 0), p.steps_per_tick);
    end
end

function log = hold(log, everyStep, steps)
    % Repeat the value of each G1 hit until the next one, except in the fields that are logged at every step.
    names = string(fieldnames(log))';
    n = size(log.(names(1)), 1);
    row = floor((0:n - 1)' / steps) * steps + 1;
    for name = setdiff(names, everyStep, "stable")
        log.(name) = log.(name)(row, :);
    end
end

function [run, v, at] = compile(schedule, p, ic, tunable)
    % The table as index lists and function handles: v holds one value per signal, at.<signal> is its index.
    keep = true(1, numel(schedule));
    for r = 1:numel(schedule)
        if schedule(r).enabled ~= "", keep(r) = p.(schedule(r).enabled); end
    end
    rows = schedule(keep);
    names = unique(signalNames(schedule), "stable");
    at = struct();
    for k = 1:numel(names), at.(names(k)) = k; end
    v = cell(1, numel(names));
    v{at.rotor_telemetry} = ic.rotor_telemetry;   % logged before the first G0 step

    n = numel(rows);
    steps = [1, p.steps_per_tick, 2 * p.steps_per_tick, p.steps_per_position];   % G0 steps per tick of G0 to G3
    every = zeros(1, n);
    kind = [rows.kind];
    run = struct("call", {cell(1, n)}, "in", {cell(1, n)}, "out", {cell(1, n)}, "state", {cell(1, n)}, ...
        "isClock", kind == "clock", "hasState", false(1, n), "one", false(1, n));
    for r = 1:n
        row = rows(r);
        inputs = extractBefore(row.inputs + ":", ":");
        run.in{r} = arrayfun(@(name) at.(name), inputs);
        run.out{r} = arrayfun(@(name) at.(name), row.outputs(:, 1)');
        if kind(r) ~= "constant"
            every(r) = steps(double(extractBetween(row.scope + "/", "/g", "/")) + 1);
        end
        call = row.call;
        run.hasState(r) = row.state ~= "";
        if row.condition ~= "" && ~p.(row.condition)
            call = row.fallback;
            run.hasState(r) = false;
        end
        if run.hasState(r) && ~contains(row.state, "("), run.state{r} = ic.(row.state); end
        if run.hasState(r) && contains(row.state, "("), run.state{r} = feval(rowFunction(row.state, false, p, ic, tunable), {}); end
        for name = inputs   % the name alone, not a field of the same name and not inside quotes
            call = regexprep(call, "(?<![\w.'])" + name + "(?![\w'])", "v{" + at.(name) + "}");
        end
        if kind(r) == "clock", continue, end
        run.call{r} = rowFunction(call, run.hasState(r), p, ic, tunable);
        run.one(r) = isscalar(run.out{r}) && ~run.hasState(r) && kind(r) == "function";
        if kind(r) == "constant" || kind(r) == "delay"   % a delay: its initial value
            v{run.out{r}} = run.call{r}(v);
        end
    end

    % Which rows hit: the pattern repeats every G3 tick; run.due maps the step in the cycle to one of the patterns.
    run.cycle = steps(end);
    hits = mod((0:run.cycle - 1)', steps) == 0;
    [patterns, ~, run.due] = unique(hits, "rows");
    work = kind == "function" | kind == "clock";
    run.fast = find(work & every == steps(1));
    run.delays = cell(1, height(patterns));
    run.slow = cell(1, height(patterns));
    for g = 1:height(patterns)
        due = ismember(every, steps(patterns(g, :)));
        run.delays{g} = find(kind == "delay" & due);
        run.slow{g} = find(work & due & every > steps(1));
    end
    checkOrder(rows, run, at, [find(work & every > steps(1)), run.fast], every == steps(1), numel(names));
end

function checkOrder(rows, run, at, order, isG0, nSignals)
    % At a shared hit every row reads values of this instant, as in the model, where Simulink sorts the blocks by their
    % lines. order holds the rows as they run: G1 to G3, then G0. Every row that makes an input must come before.
    kind = [rows.kind];
    made = zeros(1, nSignals);   % position in order of the last row that makes the signal
    exists = false(1, nSignals);
    exists([run.out{:}]) = true;
    written = false(1, nSignals);
    for r = [find(kind == "delay" | kind == "constant"), order]
        out = run.out{r};
        if numel(unique(out)) < numel(out) || (any(written(out)) && rows(r).inModel)
            % Only a row outside the model may replace a value, after the row that makes it.
            error("run_loop:writer", "row %s writes a signal that another row or output makes.", rows(r).block);
        end
        written(out) = true;
    end
    for i = 1:numel(order), made(run.out{order(i)}) = i; end
    for i = 1:numel(order)
        bad = run.in{order(i)};
        bad = bad(~exists(bad) | made(bad) >= i);
        if ~isempty(bad)
            names = string(fieldnames(at));
            error("run_loop:order", "row %s reads %s before a row makes it.", rows(order(i)).block, join(names(bad), ", "));
        end
    end
    if ~all(exists([run.in{kind == "delay"}]))
        error("run_loop:order", "a delay has an input that no row makes.");
    end
    % run_loop logs every signal but these two at the G1 hits only.
    fast = setdiff([run.out{isG0}], [at.x_k, at.rotor_telemetry]);
    slow = ["actuator_outputs_prev", "rates_sp", "torque_sp", "control", "torque_setpoint_achieved", "unallocated_torque", ...
        "vel_sp", "thrust_sp", "actuator_armed", "vehicle_land_detected", "takeoff_status", "in_contact", "rate_landed", ...
        "trajectory_setpoint", "sequence_taken_off", "sequence_disarmed"];
    if any(ismember(arrayfun(@(name) at.(name), slow), fast))
        error("run_loop:order", "a signal that is logged at the G1 hits is made by a G0 row.");
    end
end

function f = rowFunction(call, hasState, p, ic, k) %#ok<INUSD> p, ic and k are captured by the function handle
    % str2func cannot capture variables; passing p, ic and k at every call costs about a fifth of the overhead.
    if hasState
        f = eval("@(v, s) " + call);
    else
        f = eval("@(v) " + call);
    end
end

function names = signalNames(schedule)
    names = strings(1, 0);
    for row = schedule
        names = [names, extractBefore(row.inputs + ":", ":"), row.outputs(:, 1)']; %#ok<AGROW>
    end
end
