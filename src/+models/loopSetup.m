function [p, ic, cfg, k] = loopSetup(cfg)
%LOOPSETUP Parameters and initial conditions of the first-flight loop, shared by tools/run_loop.m and the model.
%   [p, ic, cfg, k] = models.loopSetup(cfg) checks cfg (the run_loop cfg, see tools/run_loop.m; error id loop:config),
%   fills its defaults and returns:
%     p   parameters that stay the same during a run and under Fast Restart (ADR-0006 D52): step sizes dt0 (G0 0.25 ms), dt1 (G1 2 ms), dt2
%         (G2 4 ms), dt3 (G3 20 ms), the counts steps_per_tick (G0 steps per G1 tick) and steps_per_position (G0 steps per G3 tick), n_steps, vehicle,
%         contact, alloc (profile without MPC_THR_HOVER + allocation + motor parameters, MC_AIRMODE as level.airmode), M, gyro_filter_on,
%         rotor (p_rotor), propulsion (p_propulsion), n_rotor,
%         environment (cfg.environment), battery_params (without initial_state_of_charge, which is in k), body_aero_params, esc_status_params, hover_thrust_params, mass_properties
%         (MassProperties: the nominal vehicle times cfg.mass_factor and cfg.inertia_factor, cg 0; the plant and the truth
%         acceleration read it, vehicle keeps the nominal values), sequence and position_loop (logical), attitude_loop and
%         attitude_timeline (logical, the rows tools/run_loop.m runs), rates_sp_rad_s (used without attitude control), mission_segments (room in the table of k for that many, 0 = no mission).
%     k   tunable values, one copy each: a change needs no recompile, also under Fast Restart, while p and the field sizes
%         stay the same. gains (px4_default_gains, MPC_THR_HOVER of the profile, then cfg.gains), external_wrench
%         (ExternalWrench), wrench_events (cfg.external_wrench_events in G0 steps, see plant.externalWrench; one event that
%         never acts when there is none), wind_white_noise (3xN unit normal numbers from
%         cfg.seed), flight_sequence (only with one; for cfg.mission the table of ctrl.missionTable) or air (without one: the setpoint timelines of cfg, position_sp the start position without position control),
%         initial_state_of_charge. The other blocks start from an Init call in the schedule table (#276). A new k needs its own ic: take both from one call.
%     ic  initial conditions: x0, battery (batteryStep state, for the start values below; the block starts from k), battery_current_total_a,
%         land_detected (VehicleLandDetected), rate_landed, armed, takeoff_state, thrust_sp, vel_sp,
%         control and status (allocator at the initial thrust), actuator_outputs (ActuatorOutputs of that control),
%         rotor (rotorArrayStepInit at the initial applied command), rotor_telemetry, rotor_speed and rotor_torque
%         (12x1, propeller torque at these speeds), force and torque (wrench of the initial speeds), sat_pos and sat_neg, thrust_g1 (thrust of the latest G1 tick, for the land detector).
%   cfg.levels (optional) chooses model levels in place of those in config/ and cfg.environment: a struct with one enum
%   member for any of the parts of tools/variant_sets.m, e.g. struct("wind", env.WindModel.dryden), or for airmode
%   (alloc.Airmode, in place of MC_AIRMODE) and esc_status (propulsion.EscStatusModel). They go into p only.
%   Motor and ESC levels change together (dcMotor with governor, gzLag with passThrough).
%   cfg.motor_params (optional): the motor file of config/vehicle, "motor_params" (default), "motor_params_lag_35ms" or "motor_params_lag_65ms".
%   cfg.command_delay_s (optional): transport delay of the speed command to the ESC in place of the one in that file, 0 to
%   0.010 s in steps of 0.25 ms, on top of the 2 ms between allocator and ESC. The controllers know neither.
%   cfg.motor_tilt_deg (optional, default 0): tilt of the motors for more yaw torque, one angle or 1x4, 0 to 5 deg, rotor 0 first
%   (propulsion.motorAxes). The plant (rotor.axis_frd) and the allocator (CA_ROTORn_AX, _AY, _AZ) get it; the gains stay, see
%   alloc.yawGainForTilt. cfg.motor_tilt_error_deg (optional, default 0): mounting error, one angle or 1x4, -5 to 5 deg, which
%   only the plant gets.
%   cfg.vehicle (optional, tools/vehicle_apply.m): struct with any of mass_kg, inertia_diag_kg_m2 (3x1, kg m^2: the plant and the truth
%   acceleration read them in place of the factors), time_constant_up_s, time_constant_down_s, esc_current_max_a (rotor_params),
%   battery_capacity_ah (battery_params), arm_length_m and motor_thrust_coeff_n_s2 (rigid_body_params: hub positions, k_F and all that
%   follows, in the plant and in the allocator of profile x500_corrected; px4_v1_18_sitl keeps PX4's own positions). Each must be a positive finite number; error id loop:config.
%   Needs config/vehicle, config/alloc, config/ctrl, config/estimator, config/profiles, config/env and config/power
%   on the path. Nothing is random or persistent: the same cfg gives the same p, ic and k.
    cfg = checkConfig(cfg);
    p = struct();
    p.dt0 = 0.00025;
    p.dt1 = 0.002;
    p.steps_per_tick = 8;
    p.dt2 = 2 * p.dt1;
    p.dt3 = 10 * p.dt1;
    p.steps_per_position = 10 * p.steps_per_tick;   % 20 ms
    p.n_steps = round(cfg.duration_s / p.dt0);

    body = vehicleOverrides(cfg, ["arm_length_m", "motor_thrust_coeff_n_s2"]);
    p.vehicle = rigid_body_params(body).rigid_body_params;
    motor = motor_params().motor_params;
    if cfg.profile == "x500_corrected"
        pAlloc = x500_corrected(body).x500_corrected;   % the allocator knows the geometry of the plant
    else
        pAlloc = feval(cfg.profile).(cfg.profile);
    end
    k = struct("gains", px4_default_gains().px4_default_gains);
    k.gains.MPC_THR_HOVER = pAlloc.MPC_THR_HOVER;
    k.gains = applyGains(k.gains, cfg.gains);
    pAlloc = rmfield(pAlloc, "MPC_THR_HOVER");   % read by the controllers only
    for source = {allocation_params().allocation_params, motor}
        names = fieldnames(source{1});
        for i = 1:numel(names)
            pAlloc.(names{i}) = source{1}.(names{i});
        end
    end
    if ~isa(pAlloc.MC_AIRMODE, "double") || ~isreal(pAlloc.MC_AIRMODE) || ~isscalar(pAlloc.MC_AIRMODE) || ...
            ~any(pAlloc.MC_AIRMODE == [0 1 2])
        error("loop:config", "MC_AIRMODE must be 0, 1 or 2.");
    end
    pAlloc.level = struct("airmode", alloc.Airmode(pAlloc.MC_AIRMODE));
    pAlloc = rmfield(pAlloc, "MC_AIRMODE");
    rotor = rotor_params(cfg.motor_params, vehicleOverrides(cfg, ["time_constant_up_s", "time_constant_down_s", "esc_current_max_a", ...
        "arm_length_m", "motor_thrust_coeff_n_s2"]));
    [rotor.p_rotor, declaredAxes] = tiltMotors(rotor.p_rotor, cfg);
    pAlloc = alloc.withRotorAxes(pAlloc, declaredAxes);
    p.alloc = pAlloc;
    p.rotor = rotor.p_rotor;
    p.propulsion = rotor.p_propulsion;
    if isfield(cfg, "command_delay_s"), p.propulsion.command_delay_s = cfg.command_delay_s; end
    propulsion.commandLinkStep(zeros(16, 1), propulsion.commandLinkStepInit(p.dt0), p.propulsion, p.dt0);   % checks the delay
    p.n_rotor = numel(p.rotor);
    p.environment = cfg.environment;   % read by plant.airDensity and plant.windStep
    battery = battery_params().battery_params;
    if isfield(cfg, "vehicle") && isfield(cfg.vehicle, "battery_capacity_ah"), battery.cell_capacity_ah = cfg.vehicle.battery_capacity_ah; end
    if isfield(cfg, "initial_state_of_charge"), battery.initial_state_of_charge = cfg.initial_state_of_charge; end
    k.initial_state_of_charge = battery.initial_state_of_charge;   % tunable, so not in p too
    p.battery_params = rmfield(battery, "initial_state_of_charge");
    p.body_aero_params = body_aero_params().body_aero_params;
    p.esc_status_params = esc_status_params().esc_status_params;
    p.hover_thrust_params = hover_thrust_params().hover_thrust_params;
    if isfield(cfg, "levels"), p = withLevels(p, cfg.levels); end
    propulsion.escStatusStepInit(p.esc_status_params, p.dt0);   % checks the parameters
    k.external_wrench = cfg.external_wrench;
    p.rates_sp_rad_s = cfg.rates_sp_rad_s;   % read only without attitude control, which the model does not fly
    k.wind_white_noise = windNoise(cfg, p.environment.level.wind, round(cfg.duration_s / p.dt1), round(60 / p.dt1));
    k.wrench_events = eventSteps(cfg.external_wrench_events, p.dt0);
    p.mass_properties = struct("mass_kg", cfg.mass_factor * p.vehicle.mass_kg, ...   % MassProperties (ADR-0006 D57)
        "inertia_kg_m2", cfg.inertia_factor * p.vehicle.inertia_kg_m2, "cg_frd_m", zeros(3, 1));
    if isfield(cfg, "vehicle")   % the vehicle panel: absolute values in place of the factors
        if isfield(cfg.vehicle, "mass_kg"), p.mass_properties.mass_kg = cfg.vehicle.mass_kg; end
        if isfield(cfg.vehicle, "inertia_diag_kg_m2"), p.mass_properties.inertia_kg_m2 = diag(cfg.vehicle.inertia_diag_kg_m2); end
    end
    p.gyro_filter_on = estimator_params().estimator_params.gyro_filter_on;
    p.M = alloc.mixMatrix(alloc.effectivenessMatrix(pAlloc));
    mission = isfield(cfg, "mission");
    p.sequence = ~isempty(cfg.flight_sequence) || mission;
    p.position_loop = cfg.position_control;
    p.attitude_loop = cfg.attitude_control;
    p.attitude_timeline = cfg.attitude_control && ~cfg.position_control;   % run_loop reads the attitude timeline at 250 Hz
    p.contact = ground_contact_params().ground_contact_params;
    p.mission_segments = 0;   % a mission and a flight sequence have other fields in k, so one cannot follow the other under Fast Restart
    if mission
        k.flight_sequence = ctrl.missionTable(cfg.mission.arm_time_s, cfg.mission.segments);
        ticks = k.flight_sequence.start_s / p.dt3;
        if any(abs(ticks - round(ticks)) > 1e-6)   % the segments switch at 50 Hz, eval.missionMetrics reads the same instant
            error("loop:config", "start_s of a mission segment must be a multiple of 20 ms.");
        end
        p.mission_segments = 64;
        k.flight_sequence = fixedSize(k.flight_sequence, p.mission_segments);
    elseif p.sequence
        k.flight_sequence = cfg.flight_sequence;   % without what ctrl.flightSequencer does not read
        unread = ["seed", "duration_s"];
        k.flight_sequence = rmfield(k.flight_sequence, unread(isfield(k.flight_sequence, unread)));
    else
        k.air = struct("position_sp_times_s", 0, "position_sp", cfg.initial_state(1:3), "yaw_sp", 0, ...
            "attitude_sp_times_s", cfg.attitude_sp_times_s, "attitude_sp_q", cfg.attitude_sp_q, ...
            "yawspeed_ff_rad_s", cfg.yawspeed_ff_rad_s, "thrust_sp", cfg.thrust_sp);
        if p.position_loop
            k.air.position_sp_times_s = cfg.position_sp_times_s;
            k.air.position_sp = cfg.position_sp;
            k.air.yaw_sp = cfg.yaw_sp;
        end
    end

    ic = struct();
    ic.x0 = cfg.initial_state;
    ic.thrust_sp = cfg.thrust_sp;
    ic.vel_sp = zeros(3, 1);
    ic.armed = true;
    ic.takeoff_state = uint8(0);
    ic.land_detected = models.airLandDetected();
    ic.rate_landed = p.sequence;   % the flight sequence starts landed
    ic.thrust_g1 = zeros(3, 1);    % thrust of the latest G1 tick, for the land detector
    if p.sequence
        ic.armed = false;
        ic.land_detected.ground_contact = true;
        ic.land_detected.maybe_landed = true;
        ic.land_detected.landed = true;
    end

    % The loop starts with the rotors at the speed of the hover command and that command pending, no start-up transient.
    % Without a torque every airmode gives the same command, so alloc.allocate serves all of them.
    [ic.control, ic.status] = alloc.allocate(zeros(3, 1), cfg.thrust_sp, p.M, pAlloc);
    [~, ic.actuator_outputs] = alloc.motorOutput(ic.control, ic.armed, pAlloc);
    cmd = ic.actuator_outputs.output;
    ic.rotor = propulsion.rotorArrayStepInit(p.rotor, cmd(1:p.n_rotor));
    [ic.sat_pos, ic.sat_neg] = ctrl.saturationFlags(ic.status.unallocated_torque, ic.status.torque_setpoint_achieved);
    % Wrench, speeds and propeller torque of the initial speeds: with motor gzLag a step with the command equal to the speed
    % leaves the speed unchanged, so these come from the L0 motor and ESC at every level. The governor starts with integrator
    % 0: its feedforward holds the speed for gzHover and gzFull; bemt at another density has a small start transient.
    % The first step brings the speeds inside the limits; the wrench comes from a second one with those speeds as the command,
    % so without a speed change, because rotor_body momentum would turn the jump to a limit into a moment.
    airDensity = plant.airDensity(ic.x0, p.environment);
    % The turbulence states start at zero, so the wind at t = 0 is the mean wind at both levels.
    air = plant.rotorEnvironment(ic.x0, p.environment.wind_ned_m_s, airDensity, p.contact.ground_z_ned_m);
    battery.level = p.battery_params.level;   % cfg.levels may have changed it
    ic.battery = power.batteryStepInit(battery);   % checks the parameters; the block starts from k.initial_state_of_charge
    ic.battery_current_total_a = 0;
    powerBus = power.batteryStep(0, ic.battery, p.battery_params, p.dt0);
    held = p.propulsion;
    held.level.motor = propulsion.MotorModel.gzLag;
    held.level.esc = propulsion.EscModel.passThrough;
    held.imbalance = false;   % the rotor angles stay 0 in this step
    [~, ~, ic.rotor] = propulsion.rotorArrayStep(cmd, ic.rotor, air, powerBus, p.rotor, held, p.dt0);
    held.imbalance = p.propulsion.imbalance;
    heldCmd = cmd;
    heldCmd(1:p.n_rotor) = [ic.rotor(1:p.n_rotor).omega_rad_s];
    % ic.rotor of this step too: the force of the imbalance belongs to the rotor angles the loop starts with.
    [rotorWrench, ic.rotor_telemetry, ic.rotor] = propulsion.rotorArrayStep(heldCmd, ic.rotor, air, powerBus, p.rotor, held, ...
        p.dt0);
    ic.rotor_speed = ic.rotor_telemetry.rotor_speed_rad_s;
    [~, ic.rotor_torque] = propulsion.propellerStep(ic.rotor_speed, air, p.rotor, p.propulsion);
    ic.rotor_speed(p.n_rotor + 1:end) = 0;   % slots no level reads; Coder takes no NaN in the tunable ic
    ic.rotor_torque(p.n_rotor + 1:end) = 0;
    if ~isequal(held.level, p.propulsion.level)
        % Duty and currents belong to the start of a step; speed and thrust stay those of t = 0. Also checks the levels.
        gain = 0;
        if p.propulsion.level.motor == propulsion.MotorModel.dcMotor
            gain = power.checkFeedbackGain(battery, p.propulsion.motor.winding_resistance_ohm, 1, p.n_rotor);   % lossless ESC
        end
        [first, ic.battery_current_total_a] = initialCurrent(cmd, ic, air, p, gain);
        for name = ["esc_duty", "motor_current_a", "battery_current_a"]
            ic.rotor_telemetry.(name) = first.(name);
        end
    end
    [ic.force, ic.torque] = plant.wrenchSum(rotorWrench, p.rotor, aero.bodyDrag(air, p.body_aero_params), k.external_wrench);
end

function s = vehicleOverrides(cfg, names)
    % The named fields that cfg.vehicle has.
    s = struct();
    if isfield(cfg, "vehicle")
        for name = names(isfield(cfg.vehicle, names))
            s.(name) = cfg.vehicle.(name);
        end
    end
end

function [rotor, declared] = tiltMotors(rotor, cfg)
    % Thrust axes of the plant (tilt and mounting error) and those the allocator knows (tilt alone).
    try
        [axis, declared] = propulsion.motorAxes([rotor.position_frd_m], [rotor.spin_dir], cfg.motor_tilt_deg, ...
            cfg.motor_tilt_error_deg);
    catch cause
        error("loop:config", "%s", cause.message);
    end
    for i = 1:numel(rotor)
        rotor(i).axis_frd = axis(:, i);
    end
end

function [telemetry, current] = initialCurrent(cmd, ic, air, p, gain)
    % Rotor telemetry of the first step and its battery current: the bus voltage depends on the current and the current on the
    % voltage. At duty 1 the current answers a current error with -gain (power.checkFeedbackGain), below duty 1 with about
    % +0.02; the step 1 / (1 + gain) at least halves the error in both cases.
    current = 0;
    for n = 1:100
        powerBus = power.batteryStep(current, ic.battery, p.battery_params, p.dt0);
        [~, telemetry] = propulsion.rotorArrayStep(cmd, ic.rotor, air, powerBus, p.rotor, p.propulsion, p.dt0);
        drawn = propulsion.batteryCurrentSum(telemetry.battery_current_a, p.rotor);
        if abs(drawn - current) <= 1e-12 * max(1, abs(drawn)), return, end
        current = current + (drawn - current) / (1 + gain);
    end
    error("loop:config", "No steady battery current for the initial rotor speeds.");
end

function m = fixedSize(m, count)
    % Room for count segments: the last one is repeated with a start that no flight reaches, so another mission keeps the sizes of k.
    n = numel(m.start_s);
    if n > count, error("loop:config", "a mission may have at most %d segments.", count); end
    for name = setdiff(string(fieldnames(m))', "arm_time_s")
        m.(name)(:, n + 1:count) = repmat(m.(name)(:, end), 1, count - n);
    end
    m.start_s(n + 1:end) = 1e9;
end

function eta = windNoise(cfg, level, ticks, minute)
    % One column per G1 tick, the first at t = 0; ticks of the run and of one minute.
    % Seed of the scenario (AGENTS.md rule 9). The table covers whole minutes, at least six, at every level, so another
    % duration up to 6 minutes or another level keeps its size (no build, Fast Restart). Without a seed the table is
    % zero; only dryden reads it and then a seed is needed.
    count = max(6, ceil(ticks / minute)) * minute + 1;
    seed = windSeed(cfg);
    if ~isempty(seed)
        eta = env.windWhiteNoise(seed, count);
    elseif level == env.WindModel.dryden
        error("loop:config", "wind level dryden needs a seed (cfg.seed or the one of the flight sequence).");
    else
        eta = zeros(3, count);
    end
end

function seed = windSeed(cfg)
    % cfg.seed, else the seed of the flight sequence, else []. Not written into cfg: a copy there would hide a later change
    % of flight_sequence.seed.
    seed = [];
    if isfield(cfg, "seed")
        seed = cfg.seed;
    elseif isfield(cfg, "flight_sequence") && isstruct(cfg.flight_sequence) && isscalar(cfg.flight_sequence) ...
            && isfield(cfg.flight_sequence, "seed")
        seed = cfg.flight_sequence.seed;
    else
        return
    end
    checkVector(seed, 1, "seed");
    if seed < 0 || seed >= 2^32 || seed ~= floor(seed)
        error("loop:config", "seed must be an integer in [0, 2^32).");
    end
end

function gains = applyGains(gains, changes)
    % cfg.gains: PX4 names of config/ctrl/px4_default_gains.m (or MPC_THR_HOVER) with another value.
    for name = string(fieldnames(changes))'
        if ~isfield(gains, name)
            error("loop:config", "gains has no parameter %s.", name);
        end
        checkVector(changes.(name), 1, "gains." + name);
        gains.(name) = changes.(name);
    end
end

function cfg = checkConfig(cfg)
    if ~isstruct(cfg) || ~isscalar(cfg)
        error("loop:config", "cfg must be a scalar struct.");
    end
    for name = ["duration_s", "initial_state", "thrust_sp"]
        if ~isfield(cfg, name)
            error("loop:config", "cfg lacks %s.", name);
        end
    end
    if ~isfield(cfg, "profile"), cfg.profile = "x500_corrected"; end
    nominal = environment_params().environment_params;
    if ~isfield(cfg, "environment"), cfg.environment = nominal; end
    cfg.environment = models.checkEnvironment(cfg.environment, nominal, "loop:config");
    if ~isfield(cfg, "rates_sp_rad_s"), cfg.rates_sp_rad_s = zeros(3, 1); end
    if ~(ischar(cfg.profile) || (isstring(cfg.profile) && isscalar(cfg.profile))) ...
            || ~any(strcmp(char(cfg.profile), {'x500_corrected', 'px4_v1_18_sitl'}))
        error("loop:config", "profile must be ""x500_corrected"" or ""px4_v1_18_sitl"".");
    end
    cfg.profile = char(cfg.profile);
    if ~isfield(cfg, "motor_params"), cfg.motor_params = "motor_params"; end
    if ~(ischar(cfg.motor_params) || (isstring(cfg.motor_params) && isscalar(cfg.motor_params))) ...
            || ~any(strcmp(cfg.motor_params, {'motor_params', 'motor_params_lag_35ms', 'motor_params_lag_65ms'}))
        error("loop:config", "motor_params must be ""motor_params"", ""motor_params_lag_35ms"" or ""motor_params_lag_65ms"".");
    end
    if ~isa(cfg.duration_s, "double") || ~isscalar(cfg.duration_s) || ~isreal(cfg.duration_s) || ~isfinite(cfg.duration_s) ...
            || cfg.duration_s <= 0 || abs(cfg.duration_s / 0.002 - round(cfg.duration_s / 0.002)) > 1e-9
        error("loop:config", "duration_s must be a positive multiple of 0.002 s.");
    end
    checkVector(cfg.initial_state, 13, "initial_state");
    checkVector(cfg.thrust_sp, 3, "thrust_sp");
    checkVector(cfg.rates_sp_rad_s, 3, "rates_sp_rad_s");
    if ~isfield(cfg, "attitude_control"), cfg.attitude_control = false; end
    if ~isfield(cfg, "attitude_sp_times_s"), cfg.attitude_sp_times_s = 0; end
    if ~isfield(cfg, "attitude_sp_q"), cfg.attitude_sp_q = [1; 0; 0; 0]; end
    if ~isfield(cfg, "yawspeed_ff_rad_s"), cfg.yawspeed_ff_rad_s = 0; end
    if ~islogical(cfg.attitude_control) || ~isscalar(cfg.attitude_control)
        error("loop:config", "attitude_control must be a logical scalar.");
    end
    k = numel(cfg.attitude_sp_times_s);
    checkTimes(cfg.attitude_sp_times_s, "attitude_sp_times_s");
    if ~isa(cfg.attitude_sp_q, "double") || ~isreal(cfg.attitude_sp_q) || ~isequal(size(cfg.attitude_sp_q), [4 k]) ...
            || ~all(isfinite(cfg.attitude_sp_q), "all") || any(abs(vecnorm(cfg.attitude_sp_q) - 1) > 1e-9)
        error("loop:config", "attitude_sp_q must be 4xK finite unit quaternions, K = numel(attitude_sp_times_s).");
    end
    if ~isa(cfg.yawspeed_ff_rad_s, "double") || ~isscalar(cfg.yawspeed_ff_rad_s) || ~isreal(cfg.yawspeed_ff_rad_s) ...
            || ~isfinite(cfg.yawspeed_ff_rad_s)
        error("loop:config", "yawspeed_ff_rad_s must be a finite real double scalar.");
    end
    if ~isfield(cfg, "external_wrench")
        cfg.external_wrench = struct("force_frd_n", zeros(3, 1), "torque_frd_nm", zeros(3, 1));
    end
    if ~isstruct(cfg.external_wrench) || ~isscalar(cfg.external_wrench) ...
            || ~isequal(sort(string(fieldnames(cfg.external_wrench))), ["force_frd_n"; "torque_frd_nm"])
        error("loop:config", "external_wrench must be an ExternalWrench struct (force_frd_n, torque_frd_nm).");
    end
    checkVector(cfg.external_wrench.force_frd_n, 3, "external_wrench.force_frd_n");
    checkVector(cfg.external_wrench.torque_frd_nm, 3, "external_wrench.torque_frd_nm");
    cfg.external_wrench = struct("force_frd_n", cfg.external_wrench.force_frd_n, ...
        "torque_frd_nm", cfg.external_wrench.torque_frd_nm);   % ICD field order
    if ~isfield(cfg, "external_wrench_events"), cfg.external_wrench_events = []; end
    checkEvents(cfg.external_wrench_events, cfg.duration_s);
    if ~isfield(cfg, "motor_tilt_deg"), cfg.motor_tilt_deg = 0; end
    if ~isfield(cfg, "motor_tilt_error_deg"), cfg.motor_tilt_error_deg = 0; end
    if isfield(cfg, "command_delay_s"), checkVector(cfg.command_delay_s, 1, "command_delay_s"); end
    if isfield(cfg, "initial_state_of_charge")
        checkVector(cfg.initial_state_of_charge, 1, "initial_state_of_charge");
        if cfg.initial_state_of_charge < 0 || cfg.initial_state_of_charge > 1
            error("loop:config", "initial_state_of_charge must be from 0 to 1.");
        end
    end
    for name = ["mass_factor", "inertia_factor"]
        if ~isfield(cfg, name), cfg.(name) = 1; end
        checkVector(cfg.(name), 1, name);
        if cfg.(name) <= 0
            error("loop:config", "%s must be positive.", name);
        end
    end
    if isfield(cfg, "vehicle")
        if ~isstruct(cfg.vehicle) || ~isscalar(cfg.vehicle)
            error("loop:config", "vehicle must be a scalar struct.");
        end
        known = ["mass_kg", "inertia_diag_kg_m2", "time_constant_up_s", "time_constant_down_s", "esc_current_max_a", "battery_capacity_ah", ...
            "arm_length_m", "motor_thrust_coeff_n_s2"];
        for name = string(fieldnames(cfg.vehicle))'
            if ~any(name == known)
                error("loop:config", "vehicle.%s is not a field the vehicle can change (%s).", name, join(known, ", "));
            end
            value = cfg.vehicle.(name);
            if ~isa(value, "double") || ~isreal(value) || ~all(isfinite(value), "all") || any(value <= 0, "all") ...
                    || numel(value) ~= 1 + 2 * (name == "inertia_diag_kg_m2")
                error("loop:config", "vehicle.%s must be a positive finite number%s.", name, ...
                    repmat(" (3 values)", 1, name == "inertia_diag_kg_m2"));
            end
        end
    end
    if ~isfield(cfg, "gains"), cfg.gains = struct(); end
    if ~isstruct(cfg.gains) || ~isscalar(cfg.gains)
        error("loop:config", "gains must be a scalar struct.");
    end
    if ~isfield(cfg, "position_control"), cfg.position_control = false; end
    if ~islogical(cfg.position_control) || ~isscalar(cfg.position_control)
        error("loop:config", "position_control must be a logical scalar.");
    end
    if ~isfield(cfg, "flight_sequence"), cfg.flight_sequence = []; end
    if ~isempty(cfg.flight_sequence) && (~isstruct(cfg.flight_sequence) || ~cfg.position_control)
        error("loop:config", "flight_sequence must be a scenario struct and needs position_control.");
    end
    if isfield(cfg, "mission")
        if ~isempty(cfg.flight_sequence) || ~cfg.position_control
            error("loop:config", "a mission needs position_control and replaces flight_sequence.");
        end
        if ~isstruct(cfg.mission) || ~isscalar(cfg.mission) || ~all(isfield(cfg.mission, ["arm_time_s", "segments"]))
            error("loop:config", "mission must be a struct with arm_time_s and segments.");
        end
    end
    if cfg.position_control
        if ~cfg.attitude_control
            error("loop:config", "position_control needs attitude_control.");
        end
    end
    if cfg.position_control && isempty(cfg.flight_sequence) && ~isfield(cfg, "mission")
        if ~isfield(cfg, "position_sp"), error("loop:config", "cfg lacks position_sp."); end
        if ~isfield(cfg, "position_sp_times_s"), cfg.position_sp_times_s = 0; end
        if ~isfield(cfg, "yaw_sp"), cfg.yaw_sp = 0; end
        checkTimes(cfg.position_sp_times_s, "position_sp_times_s");
        if ~isa(cfg.position_sp, "double") || ~isreal(cfg.position_sp) ...
                || ~isequal(size(cfg.position_sp), [3 numel(cfg.position_sp_times_s)]) || ~all(isfinite(cfg.position_sp), "all")
            error("loop:config", "position_sp must be 3xK finite, K = numel(position_sp_times_s).");
        end
        if ~isa(cfg.yaw_sp, "double") || ~isscalar(cfg.yaw_sp) || ~isreal(cfg.yaw_sp) || ~isfinite(cfg.yaw_sp)
            error("loop:config", "yaw_sp must be a finite real double scalar.");
        end
    end
end

function steps = eventSteps(events, dt0)
    % The wrench events in G0 steps, one column per event.
    if isempty(events)   % one event that never acts: no empty arrays in the model parameters
        steps = struct("start_step", 0, "end_step", 0, "force_frd_n", zeros(3, 1), "torque_frd_nm", zeros(3, 1));
        return
    end
    first = round([events.start_s] / dt0);
    steps = struct("start_step", first, "end_step", first + round([events.duration_s] / dt0), ...
        "force_frd_n", [events.force_frd_n], "torque_frd_nm", [events.torque_frd_nm]);
end

function checkEvents(events, duration)
    if isempty(events)
        return
    end
    if ~isstruct(events) || ~isvector(events) || ~isequal(sort(string(fieldnames(events))), ...
            ["duration_s"; "force_frd_n"; "start_s"; "torque_frd_nm"])
        error("loop:config", "external_wrench_events must have the fields start_s, duration_s, force_frd_n, torque_frd_nm.");
    end
    dt0 = 0.00025;
    for i = 1:numel(events)
        e = events(i);
        checkVector(e.start_s, 1, "external_wrench_events.start_s");
        checkVector(e.duration_s, 1, "external_wrench_events.duration_s");
        checkVector(e.force_frd_n, 3, "external_wrench_events.force_frd_n");
        checkVector(e.torque_frd_nm, 3, "external_wrench_events.torque_frd_nm");
        steps = [e.start_s, e.duration_s] / dt0;
        if any(round(steps) < 1) || any(abs(steps - round(steps)) > 1e-6)
            error("loop:config", "start_s and duration_s of an external wrench event must be positive multiples of 0.25 ms.");
        end
        if sum(round(steps)) > round(duration / dt0)
            error("loop:config", "an external wrench event must end within duration_s.");
        end
    end
end

function checkTimes(t, name)
    if ~isa(t, "double") || ~isreal(t) || ~isrow(t) || ~all(isfinite(t)) || t(1) ~= 0 || any(diff(t) <= 0)
        error("loop:config", "%s must be a finite ascending row starting at 0.", name);
    end
end

function checkVector(x, n, name)
    if ~isa(x, "double") || ~isreal(x) || issparse(x) || ~isequal(size(x), [n 1]) || ~all(isfinite(x))
        error("loop:config", "%s must be a finite real %dx1 double.", name, n);
    end
end

function p = withLevels(p, levels)
    % cfg.levels in place of the levels in p. The level structs in p say which parts exist and the enum class of each.
    if ~isstruct(levels) || ~isscalar(levels)
        error("loop:config", "levels must be a scalar struct.");
    end
    owners = ["propulsion", "environment", "body_aero_params", "battery_params", "alloc", "esc_status_params"];
    for part = string(fieldnames(levels))'
        owner = owners(arrayfun(@(o) isfield(p.(o).level, part), owners));
        level = levels.(part);
        if isempty(owner) || ~isscalar(level) || class(level) ~= string(class(p.(owner).level.(part)))
            error("loop:config", "levels.%s is not a level of a swappable part.", part);
        end
        p.(owner).level.(part) = level;
    end
    if (p.propulsion.level.motor == propulsion.MotorModel.dcMotor) ~= (p.propulsion.level.esc == propulsion.EscModel.governor)
        error("loop:config", "Motor and ESC levels change together: dcMotor with governor, gzLag with passThrough.");
    end
end
