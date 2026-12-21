function log = run_loop(cfg)
%RUN_LOOP MATLAB loop harness: plant, motors, estimator, controllers, allocation and output stage, no Simulink.
%   log = run_loop(cfg) runs the step functions the model will wire, at their rates with integer step counters:
%     G0  0.25 ms (4 kHz)  plant.rotorEnvironment, propulsion.rotorArrayStep, plant.wrenchSum, plant.rk4Step
%     G1  2 ms (500 Hz)    estimator.truthToEstimate, ctrl.saturationFlags, ctrl.rateControl, alloc.allocate,
%                          alloc.motorOutput, and a one-sample delay on the rotor speed command
%     G2  4 ms (250 Hz)    ctrl.attitudeControl (cfg.attitude_control true), run before the rate control of the same
%                          instant on the estimate of that instant (no extra delay)
%     G3  20 ms (50 Hz)    ctrl.positionControl (cfg.position_control true), run before G2 of the same instant on the
%                          estimate of that instant; without a flight sequence: in flight (takeoff state 5, no ground
%                          contact), hover thrust signal MPC_THR_HOVER of the profile. With cfg.flight_sequence, in this order:
%                          ctrl.flightSequencer, ctrl.takeoffStep, ctrl.positionControl, ctrl.landDetector. The land detector
%                          output is used from the next 20 ms tick by all its readers, the rate control included; it reads
%                          the thrust of the latest G1 tick. No hover thrust estimate (NaN).
%   With position control off, the attitude setpoint, the rate setpoint (when attitude control is off) and the normalised
%   thrust come from cfg. Init functions are the model's (spec D8); nothing is persistent, so the same cfg gives a
%   bit-identical log (AGENTS.md rule 9).
%   Needs src, config/vehicle, config/alloc, config/ctrl, config/estimator and config/profiles on the path.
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
%   constant over the run; default zero) is added by plant.wrenchSum at every G0 step; a time-varying impulse is #57.
%   flight_sequence (scenario struct, config/scenario_first_flight.m; needs position_control): the loop starts disarmed on
%   the ground (initial_state from plant.groundRestState), the sequencer replaces position_sp and yaw_sp, the ground contact
%   of config/vehicle acts on the plant and on the truth acceleration, a disarmed vehicle has stopped rotors and a zero rate
%   integrator (the yaw torque filter is kept), and the rate integrator is frozen while maybe landed or landed. Without it
%   the loop is in the air.
%   log fields at 4 kHz, N + 1 rows from t = 0 (G1 values held between ticks): time_s, state (13 columns),
%   rotor_speed_rad_s (4), motor_cmd_rad_s (4, applied command), rates_sp (3), torque_sp (3), control (4, allocator
%   output; actuator_motors is NaN when disarmed),
%   torque_setpoint_achieved (logical), unallocated_torque (3), vel_sp (3, m/s NED, 0 without position control),
%   thrust_sp (3, normalised FRD, the thrust given to the allocator), takeoff_state (uint8, 0 without a flight sequence),
%   armed, ground_contact, maybe_landed, landed, in_contact (logical; in_contact is the plant's contact force, updated at G1).
%   Error id: loop:config.
    cfg = checkConfig(cfg);
    dt0 = 0.00025;
    dt1 = 0.002;
    stepsPerTick = 8;
    nSteps = round(cfg.duration_s / dt0);

    vehicle = rigid_body_params().rigid_body_params;
    motor = motor_params().motor_params;
    gains = px4_default_gains().px4_default_gains;
    pAlloc = feval(cfg.profile).(cfg.profile);
    for source = {allocation_params().allocation_params, motor}
        names = fieldnames(source{1});
        for k = 1:numel(names)
            pAlloc.(names{k}) = source{1}.(names{k});
        end
    end
    rotor = rotor_params();
    pRotor = rotor.p_rotor;
    pPropulsion = rotor.p_propulsion;
    nRotor = numel(pRotor);
    groundZ = ground_contact_params().ground_contact_params.ground_z_ned_m;
    wind = zeros(3, 1);          % m/s NED, until #63
    airDensity = 1.225;          % kg/m^3, until #63
    power = struct("bus_voltage_v", 14.8);   % V, L0 PowerBus constant (not read by the rotor group at L0)
    bodyAero = struct("force_frd_n", zeros(3, 1), "torque_frd_nm", zeros(3, 1));   % ExternalWrench, zero at L0
    pEst = struct("gyro_filter_on", estimator_params().estimator_params.gyro_filter_on, ...
        "IMU_GYRO_CUTOFF", gains.IMU_GYRO_CUTOFF, "IMU_DGYRO_CUTOFF", gains.IMU_DGYRO_CUTOFF, ...
        "gravity_m_s2", vehicle.gravity_m_s2);

    M = alloc.mixMatrix(alloc.effectivenessMatrix(pAlloc));
    x = cfg.initial_state;
    sEst = estimator.truthToEstimateInit(pEst);
    sRate = ctrl.rateControlInit(gains);
    sAtt = ctrl.attitudeControlInit(gains);
    ratesSp = cfg.rates_sp_rad_s;
    thrustSp = cfg.thrust_sp;
    velSp = zeros(3, 1);
    stepsPerPosition = 10 * stepsPerTick;   % 20 ms
    sequence = ~isempty(cfg.flight_sequence);
    armed = true;
    takeoffState = uint8(0);
    landDetected = struct("timestamp", uint64(0), "ground_contact", false, "maybe_landed", false, "landed", false, ...
        "has_low_throttle", false, "vertical_movement", false, "horizontal_movement", false, "rotational_movement", false);
    inContact = false;
    rateLanded = sequence;   % the flight sequence starts landed
    thrustG1 = zeros(3, 1);   % thrust of the latest G1 tick, for the land detector
    if cfg.position_control
        pPos = gains;
        pPos.MPC_THR_HOVER = pAlloc.MPC_THR_HOVER;
        sPos = ctrl.positionControlInit(pPos, ~sequence);
    end
    if sequence
        contact = ground_contact_params().ground_contact_params;
        armed = false;
        sSeq = ctrl.flightSequencerInit(pPos, cfg.flight_sequence);
        sTko = ctrl.takeoffStepInit(pPos, false);
        sLand = ctrl.landDetectorInit(pPos, false);
        landDetected.ground_contact = true;
        landDetected.maybe_landed = true;
        landDetected.landed = true;
    end

    % The loop starts with the rotors at the speed of the hover command and that command pending, no start-up transient.
    [control, status] = alloc.allocate(zeros(3, 1), cfg.thrust_sp, M, pAlloc);
    [~, outputs] = alloc.motorOutput(control, armed, pAlloc);
    cmdPending = outputs.output;
    cmdApplied = cmdPending;
    sRotor = propulsion.rotorArrayStepInit(pRotor, cmdApplied(1:nRotor));
    torque = zeros(3, 1);
    [satPos, satNeg] = ctrl.saturationFlags(status.unallocated_torque, status.torque_setpoint_achieved);

    log = struct("time_s", (0:nSteps)' * dt0, "state", zeros(nSteps + 1, 13), "rotor_speed_rad_s", zeros(nSteps + 1, 4), ...
        "motor_cmd_rad_s", zeros(nSteps + 1, 4), "rates_sp", zeros(nSteps + 1, 3), "torque_sp", zeros(nSteps + 1, 3), "control", zeros(nSteps + 1, 4), ...
        "torque_setpoint_achieved", false(nSteps + 1, 1), "unallocated_torque", zeros(nSteps + 1, 3), ...
        "vel_sp", zeros(nSteps + 1, 3), "thrust_sp", zeros(nSteps + 1, 3), "takeoff_state", zeros(nSteps + 1, 1, "uint8"), ...
        "armed", false(nSteps + 1, 1), "ground_contact", false(nSteps + 1, 1), "maybe_landed", false(nSteps + 1, 1), ...
        "landed", false(nSteps + 1, 1), "in_contact", false(nSteps + 1, 1));
    % Wrench of the initial speeds: a step with the command equal to the speed leaves the speed unchanged. L0 only:
    % a level with an ESC integrator or rotor momentum (#86, #87) needs its own initial wrench here.
    [rotorWrench, rotorTelemetry] = propulsion.rotorArrayStep(cmdApplied, sRotor, ...
        plant.rotorEnvironment(x, wind, airDensity, groundZ), power, pRotor, pPropulsion, dt0);
    [force, torqueBody] = plant.wrenchSum(rotorWrench, pRotor, bodyAero, cfg.external_wrench);

    for k = 0:nSteps
        if mod(k, stepsPerTick) == 0
            % G1: the estimator reads the truth at the start of the tick; the command computed now is applied next tick.
            % force and torqueBody: the rotor wrench of the latest G0 step
            if sequence
                [contactForce, contactTorque] = plant.contactWrench(x, contact);
                inContact = any(contactForce ~= 0);
                dx = plant.rigidBodyDerivative(x, force + contactForce, torqueBody + contactTorque, vehicle);
            else
                dx = plant.rigidBodyDerivative(x, force, torqueBody, vehicle);
            end
            [est, sEst] = estimator.truthToEstimate(truthTopics(x, dx, k * dt0), sEst, pEst, dt1);
            av = est.vehicle_angular_velocity;
            if cfg.position_control && mod(k, stepsPerPosition) == 0
                lpos = est.vehicle_local_position;
                rateLanded = landDetected.maybe_landed || landDetected.landed;   % previous 20 ms tick, as G3 reads it
                if sequence
                    [trajectory, actuatorArmed, sSeq] = ctrl.flightSequencer(lpos, landDetected, sSeq, pPos, cfg.flight_sequence);
                    armed = actuatorArmed.armed;
                    [takeoffStatus, speedUp, sTko] = ctrl.takeoffStep(armed, landDetected.landed, trajectory, lpos, sTko, ...
                        pPos, 10 * dt1);
                    takeoffState = takeoffStatus.takeoff_state;
                    positionState = takeoffState;
                    hover = NaN;
                else
                    col = find(cfg.position_sp_times_s <= k * dt0 + 1e-12, 1, "last");
                    trajectory = struct("timestamp", lpos.timestamp, "position", cfg.position_sp(:, col), "velocity", NaN(3, 1), ...
                        "acceleration", NaN(3, 1), "yaw", cfg.yaw_sp, "yawspeed", NaN);
                    positionState = uint8(5);
                    speedUp = pPos.MPC_Z_VEL_MAX_UP;
                    hover = pPos.MPC_THR_HOVER;
                end
                [attSp, lposSp, ~, sPos] = ctrl.positionControl(lpos, trajectory, positionState, speedUp, ...
                    landDetected.ground_contact, hover, sPos, pPos, 10 * dt1);
                qSp = attSp.q_d;
                yawspeedFf = attSp.yaw_sp_move_rate;
                thrustSp = attSp.thrust_body;
                velSp = [lposSp.vx; lposSp.vy; lposSp.vz];
                if sequence
                    thrustMsg = struct("timestamp", lpos.timestamp, "timestamp_sample", lpos.timestamp, "xyz", thrustG1);
                    [landDetected, sLand] = ctrl.landDetector(lpos, av, est.vehicle_acceleration, thrustMsg, trajectory, ...
                        armed, NaN, sLand, pPos);
                end
            end
            if cfg.attitude_control && mod(k, 2 * stepsPerTick) == 0
                if ~cfg.position_control
                    col = find(cfg.attitude_sp_times_s <= k * dt0 + 1e-12, 1, "last");
                    qSp = cfg.attitude_sp_q(:, col);
                    yawspeedFf = cfg.yawspeed_ff_rad_s;
                end
                [ratesSp, sAtt] = ctrl.attitudeControl(est.vehicle_attitude.q, qSp, yawspeedFf, sAtt, gains, 2 * dt1);
            end
            if ~armed
                sRate = ctrl.rateControlResetIntegral(sRate);
            end
            [torque, sRate] = ctrl.rateControl(ratesSp, av.xyz, av.xyz_derivative, ~armed || rateLanded, satPos, satNeg, ...
                sRate, gains, dt1);
            [control, status] = alloc.allocate(torque, thrustSp, M, pAlloc);
            thrustG1 = thrustSp;
            [~, outputs] = alloc.motorOutput(control, armed, pAlloc);
            [satPos, satNeg] = ctrl.saturationFlags(status.unallocated_torque, status.torque_setpoint_achieved);
            cmdApplied = cmdPending;
            cmdPending = outputs.output;
        end
        log.state(k + 1, :) = x';
        log.rotor_speed_rad_s(k + 1, :) = rotorTelemetry.rotor_speed_rad_s(1:nRotor)';
        log.motor_cmd_rad_s(k + 1, :) = cmdApplied(1:nRotor)';
        log.rates_sp(k + 1, :) = ratesSp';
        log.torque_sp(k + 1, :) = torque';
        log.control(k + 1, :) = control';
        log.torque_setpoint_achieved(k + 1) = status.torque_setpoint_achieved;
        log.unallocated_torque(k + 1, :) = status.unallocated_torque';
        log.vel_sp(k + 1, :) = velSp';
        log.thrust_sp(k + 1, :) = thrustSp';
        log.takeoff_state(k + 1) = takeoffState;
        log.armed(k + 1) = armed;
        log.ground_contact(k + 1) = landDetected.ground_contact;
        log.maybe_landed(k + 1) = landDetected.maybe_landed;
        log.landed(k + 1) = landDetected.landed;
        log.in_contact(k + 1) = inContact;
        if k < nSteps
            % G0: rotor group from the start-of-step state x_k, wrench about the origin, plant
            env = plant.rotorEnvironment(x, wind, airDensity, groundZ);
            [rotorWrench, rotorTelemetry, sRotor] = propulsion.rotorArrayStep(cmdApplied, sRotor, env, power, ...
                pRotor, pPropulsion, dt0);
            [force, torqueBody] = plant.wrenchSum(rotorWrench, pRotor, bodyAero, cfg.external_wrench);
            if sequence
                x = plant.rk4Step(x, force, torqueBody, dt0, vehicle, contact);
            else
                x = plant.rk4Step(x, force, torqueBody, dt0, vehicle);
            end
        end
    end
end

function gt = truthTopics(x, dx, t)
% The three *_groundtruth topics from the plant state (only the fields truthToEstimate reads).
    stamp = util.timeSToUs(t);
    gt = struct();
    gt.vehicle_local_position_groundtruth = struct("timestamp", stamp, "timestamp_sample", stamp, ...
        "x", x(1), "y", x(2), "z", x(3), "vx", x(4), "vy", x(5), "vz", x(6), "heading", frames.quatToYaw(x(7:10)), ...
        "ax", dx(4), "ay", dx(5), "az", dx(6));
    gt.vehicle_attitude_groundtruth = struct("timestamp", stamp, "timestamp_sample", stamp, "q", x(7:10));
    gt.vehicle_angular_velocity_groundtruth = struct("timestamp", stamp, "timestamp_sample", stamp, ...
        "xyz", x(11:13), "xyz_derivative", dx(11:13));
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
    if ~isfield(cfg, "rates_sp_rad_s"), cfg.rates_sp_rad_s = zeros(3, 1); end
    if ~(ischar(cfg.profile) || (isstring(cfg.profile) && isscalar(cfg.profile))) ...
            || ~any(strcmp(char(cfg.profile), {'x500_corrected', 'px4_v1_18_sitl'}))
        error("loop:config", "profile must be ""x500_corrected"" or ""px4_v1_18_sitl"".");
    end
    cfg.profile = char(cfg.profile);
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
    if ~isfield(cfg, "position_control"), cfg.position_control = false; end
    if ~islogical(cfg.position_control) || ~isscalar(cfg.position_control)
        error("loop:config", "position_control must be a logical scalar.");
    end
    if ~isfield(cfg, "flight_sequence"), cfg.flight_sequence = []; end
    if ~isempty(cfg.flight_sequence) && (~isstruct(cfg.flight_sequence) || ~cfg.position_control)
        error("loop:config", "flight_sequence must be a scenario struct and needs position_control.");
    end
    if cfg.position_control
        if ~cfg.attitude_control
            error("loop:config", "position_control needs attitude_control.");
        end
    end
    if cfg.position_control && isempty(cfg.flight_sequence)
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
