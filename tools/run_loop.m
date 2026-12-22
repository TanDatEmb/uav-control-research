function [log, events] = run_loop(cfg)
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
%   Needs src, config/vehicle, config/alloc, config/ctrl, config/estimator, config/profiles, config/env and config/power on
%   the path. Parameters and initial conditions come from models.loopSetup (shared with models/uav_first_flight.slx).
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
%   external_wrench_events (optional struct array, default none; run_loop only, the model has no such input): start_s and
%   duration_s (s, positive multiples of 0.25 ms), force_frd_n (3x1 N) and torque_frd_nm (3x1 N m), FRD at the body
%   origin. Each event adds its wrench to external_wrench at the G0 steps from start_s up to, not including, start_s +
%   duration_s; events may overlap and must end within the run.
%   mass_factor and inertia_factor (optional, default 1): the true mass and inertia over the nominal ones of
%   config/vehicle (MassProperties bus, ADR-0006 D57); controllers, allocator and estimator keep the nominal values.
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
%   [log, events] = run_loop(cfg) also returns the discrete events the model is checked against, at 4 kHz like log
%   (all false or 0 without a flight sequence): rate_landed (the landed flag the rate control used, logical),
%   sequence_setpoint (6: position and velocity of the latest trajectory setpoint of ctrl.flightSequencer, m and m/s
%   NED, NaN where unset), sequence_taken_off and sequence_disarmed (its state taken_off and disarm.state, logical).
%   Error id: loop:config.
    [p, ic, cfg] = models.loopSetup(cfg);   % parameters, initial conditions and cfg defaults, shared with the model
    dt0 = p.dt0;
    dt1 = p.dt1;
    stepsPerTick = p.steps_per_tick;
    nSteps = p.n_steps;
    vehicle = plant.withMassProperties(p.vehicle, p.mass_properties);
    gains = p.gains;
    pAlloc = p.alloc;
    pRotor = p.rotor;
    pPropulsion = p.propulsion;
    nRotor = p.n_rotor;
    groundZ = p.ground_z_ned_m;
    wind = p.wind_ned_m_s;
    airDensity = p.air_density_kg_m3;
    power = p.power;
    bodyAero = p.body_aero;
    pEst = p.est;
    M = p.M;

    x = ic.x0;
    sEst = ic.est;
    sRate = ic.rate;
    sAtt = ic.att;
    ratesSp = ic.rates_sp;
    thrustSp = ic.thrust_sp;
    velSp = ic.vel_sp;
    stepsPerPosition = p.steps_per_position;
    sequence = p.sequence;
    armed = ic.armed;
    takeoffState = ic.takeoff_state;
    landDetected = ic.land_detected;
    inContact = false;
    rateLanded = ic.rate_landed;
    thrustG1 = ic.thrust_g1;
    if cfg.position_control
        pPos = p.pos;
        sPos = ic.pos;
    end
    if sequence
        contact = p.contact;
        sSeq = ic.seq;
        sTko = ic.tko;
        sLand = ic.land;
    end

    control = ic.control;
    status = ic.status;
    cmdPending = ic.actuator_outputs.output;
    cmdApplied = cmdPending;
    sRotor = ic.rotor;
    torque = zeros(3, 1);
    satPos = ic.sat_pos;
    satNeg = ic.sat_neg;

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
    rotorTelemetry = ic.rotor_telemetry;
    force = ic.force;
    torqueBody = ic.torque;

    wrenchEvents = cfg.external_wrench_events;
    eventStart = zeros(1, numel(wrenchEvents));   % first G0 step of each event
    eventEnd = eventStart;                        % first G0 step after it
    for e = 1:numel(wrenchEvents)
        eventStart(e) = round(wrenchEvents(e).start_s / dt0);
        eventEnd(e) = eventStart(e) + round(wrenchEvents(e).duration_s / dt0);
    end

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
            [est, sEst] = estimator.truthToEstimate(plant.truthTopics(x, dx, k * dt0), sEst, pEst, dt1);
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
        if wantEvents
            events.rate_landed(k + 1) = rateLanded;
            if sequence
                events.sequence_setpoint(k + 1, :) = [trajectory.position', trajectory.velocity'];
                events.sequence_taken_off(k + 1) = sSeq.taken_off;
                events.sequence_disarmed(k + 1) = sSeq.disarm.state;
            end
        end
        if k < nSteps
            % G0: rotor group from the start-of-step state x_k, wrench about the origin, plant
            env = plant.rotorEnvironment(x, wind, airDensity, groundZ);
            [rotorWrench, rotorTelemetry, sRotor] = propulsion.rotorArrayStep(cmdApplied, sRotor, env, power, ...
                pRotor, pPropulsion, dt0);
            externalWrench = cfg.external_wrench;
            for e = find(k >= eventStart & k < eventEnd)
                externalWrench.force_frd_n = externalWrench.force_frd_n + wrenchEvents(e).force_frd_n;
                externalWrench.torque_frd_nm = externalWrench.torque_frd_nm + wrenchEvents(e).torque_frd_nm;
            end
            [force, torqueBody] = plant.wrenchSum(rotorWrench, pRotor, bodyAero, externalWrench);
            if sequence
                x = plant.rk4Step(x, force, torqueBody, dt0, vehicle, contact);
            else
                x = plant.rk4Step(x, force, torqueBody, dt0, vehicle);
            end
        end
    end
end

