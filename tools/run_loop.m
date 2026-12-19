function log = run_loop(cfg)
%RUN_LOOP MATLAB loop harness: plant, motors, estimator, rate control, allocation and output stage, no Simulink.
%   log = run_loop(cfg) runs the step functions the model will wire, at their rates with integer step counters:
%     G0  0.25 ms (4 kHz)  propulsion.motorStep, plant.quadXWrench, plant.rk4Step
%     G1  2 ms (500 Hz)    estimator.truthToEstimate, ctrl.saturationFlags, ctrl.rateControl, alloc.allocate,
%                          alloc.motorOutput, and a one-sample delay on the rotor speed command
%     G2  4 ms (250 Hz)    ctrl.attitudeControl (cfg.attitude_control true), run before the rate control of the same
%                          instant on the estimate of that instant (no extra delay)
%   G3 (position, takeoff, land detector, 20 ms) is added by issues #54 and #55; the attitude setpoint, the rate
%   setpoint (when attitude control is off) and the normalised thrust come from cfg until then. Init functions are the model's (spec D8); nothing
%   is persistent, so the same cfg gives a bit-identical log (AGENTS.md rule 9).
%   Needs src, config/vehicle, config/alloc, config/ctrl, config/estimator and config/profiles on the path.
%   cfg fields: duration_s (s, a multiple of 0.002), initial_state (13x1 [pos NED; vel; q wxyz; rates FRD]),
%   thrust_sp (3x1 normalised, FRD, hover is [0; 0; -MPC_THR_HOVER]); optional profile ("x500_corrected" or
%   "px4_v1_18_sitl", default x500_corrected), rates_sp_rad_s (3x1, default 0, used when attitude_control is false),
%   attitude_control (logical, default false), attitude_sp_times_s (1xK ascending, first 0) and attitude_sp_q (4xK unit
%   quaternions, FRD to NED; the setpoint at time t is the column of the last time <= t; default one identity column),
%   yawspeed_ff_rad_s (default 0). The loop is in the air: ground contact
%   (and its effect on the truth acceleration the estimator sees) comes with the landing issue #55. The local_position
%   heading field stays 0: the attitude controller reads vehicle_attitude.q, the heading is first needed by #54.
%   log fields at 4 kHz, N + 1 rows from t = 0 (G1 values held between ticks): time_s, state (13 columns),
%   rotor_speed_rad_s (4), motor_cmd_rad_s (4, applied command), rates_sp (3), torque_sp (3), control (4, actuator_motors),
%   torque_setpoint_achieved (logical), unallocated_torque (3).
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
    pMotor = struct("time_constant_up_s", motor.time_constant_up_s, "time_constant_down_s", motor.time_constant_down_s, ...
        "SIM_GZ_EC_MAX", motor.SIM_GZ_EC_MAX, "motor_thrust_coeff_n_s2", vehicle.motor_thrust_coeff_n_s2);
    pEst = struct("gyro_filter_on", estimator_params().estimator_params.gyro_filter_on, ...
        "IMU_GYRO_CUTOFF", gains.IMU_GYRO_CUTOFF, "IMU_DGYRO_CUTOFF", gains.IMU_DGYRO_CUTOFF, ...
        "gravity_m_s2", vehicle.gravity_m_s2);

    M = alloc.mixMatrix(alloc.effectivenessMatrix(pAlloc));
    x = cfg.initial_state;
    sEst = estimator.truthToEstimateInit(pEst);
    sRate = ctrl.rateControlInit(gains);
    sAtt = ctrl.attitudeControlInit(gains);
    ratesSp = cfg.rates_sp_rad_s;

    % The loop starts with the rotors at the speed of the hover command and that command pending, no start-up transient.
    [control, status] = alloc.allocate(zeros(3, 1), cfg.thrust_sp, M, pAlloc);
    [~, outputs] = alloc.motorOutput(control, true, pAlloc);
    cmdPending = outputs.output(1:4);
    cmdApplied = cmdPending;
    sMotor = propulsion.motorStepInit(pMotor, cmdApplied);
    torque = zeros(3, 1);
    [satPos, satNeg] = ctrl.saturationFlags(status.unallocated_torque, status.torque_setpoint_achieved);

    log = struct("time_s", (0:nSteps)' * dt0, "state", zeros(nSteps + 1, 13), "rotor_speed_rad_s", zeros(nSteps + 1, 4), ...
        "motor_cmd_rad_s", zeros(nSteps + 1, 4), "rates_sp", zeros(nSteps + 1, 3), "torque_sp", zeros(nSteps + 1, 3), "control", zeros(nSteps + 1, 4), ...
        "torque_setpoint_achieved", false(nSteps + 1, 1), "unallocated_torque", zeros(nSteps + 1, 3));
    thrust = vehicle.motor_thrust_coeff_n_s2 * sMotor.omega_rad_s .^ 2;
    force = zeros(3, 1);
    torqueBody = zeros(3, 1);

    for k = 0:nSteps
        if mod(k, stepsPerTick) == 0
            % G1: the estimator reads the truth at the start of the tick; the command computed now is applied next tick.
            [force, torqueBody] = plant.quadXWrench(thrust, vehicle);
            dx = plant.rigidBodyDerivative(x, force, torqueBody, vehicle);
            [est, sEst] = estimator.truthToEstimate(truthTopics(x, dx, k * dt0), sEst, pEst, dt1);
            av = est.vehicle_angular_velocity;
            if cfg.attitude_control && mod(k, 2 * stepsPerTick) == 0
                col = find(cfg.attitude_sp_times_s <= k * dt0 + 1e-12, 1, "last");
                [ratesSp, sAtt] = ctrl.attitudeControl(est.vehicle_attitude.q, cfg.attitude_sp_q(:, col), cfg.yawspeed_ff_rad_s, sAtt, gains, 2 * dt1);
            end
            [torque, sRate] = ctrl.rateControl(ratesSp, av.xyz, av.xyz_derivative, false, satPos, satNeg, sRate, gains, dt1);
            [control, status] = alloc.allocate(torque, cfg.thrust_sp, M, pAlloc);
            [~, outputs] = alloc.motorOutput(control, true, pAlloc);
            [satPos, satNeg] = ctrl.saturationFlags(status.unallocated_torque, status.torque_setpoint_achieved);
            cmdApplied = cmdPending;
            cmdPending = outputs.output(1:4);
        end
        log.state(k + 1, :) = x';
        log.rotor_speed_rad_s(k + 1, :) = sMotor.omega_rad_s';
        log.motor_cmd_rad_s(k + 1, :) = cmdApplied';
        log.rates_sp(k + 1, :) = ratesSp';
        log.torque_sp(k + 1, :) = torque';
        log.control(k + 1, :) = control';
        log.torque_setpoint_achieved(k + 1) = status.torque_setpoint_achieved;
        log.unallocated_torque(k + 1, :) = status.unallocated_torque';
        if k < nSteps
            % G0: motors, wrench, plant
            [omega, thrust, sMotor] = propulsion.motorStep(cmdApplied, sMotor, pMotor, dt0);
            [force, torqueBody] = plant.quadXWrench(thrust, vehicle);
            x = plant.rk4Step(x, force, torqueBody, dt0, vehicle);
            sMotor.omega_rad_s = omega;
        end
    end
end

function gt = truthTopics(x, dx, t)
% The three *_groundtruth topics from the plant state (only the fields truthToEstimate reads).
    stamp = util.timeSToUs(t);
    gt = struct();
    gt.vehicle_local_position_groundtruth = struct("timestamp", stamp, "timestamp_sample", stamp, ...
        "x", x(1), "y", x(2), "z", x(3), "vx", x(4), "vy", x(5), "vz", x(6), "heading", 0, ...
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
    if ~isa(cfg.attitude_sp_times_s, "double") || ~isreal(cfg.attitude_sp_times_s) || ~isrow(cfg.attitude_sp_times_s) ...
            || ~all(isfinite(cfg.attitude_sp_times_s)) || cfg.attitude_sp_times_s(1) ~= 0 || any(diff(cfg.attitude_sp_times_s) <= 0)
        error("loop:config", "attitude_sp_times_s must be a finite ascending row starting at 0.");
    end
    if ~isa(cfg.attitude_sp_q, "double") || ~isreal(cfg.attitude_sp_q) || ~isequal(size(cfg.attitude_sp_q), [4 k]) ...
            || ~all(isfinite(cfg.attitude_sp_q), "all") || any(abs(vecnorm(cfg.attitude_sp_q) - 1) > 1e-9)
        error("loop:config", "attitude_sp_q must be 4xK finite unit quaternions, K = numel(attitude_sp_times_s).");
    end
    if ~isa(cfg.yawspeed_ff_rad_s, "double") || ~isscalar(cfg.yawspeed_ff_rad_s) || ~isreal(cfg.yawspeed_ff_rad_s) ...
            || ~isfinite(cfg.yawspeed_ff_rad_s)
        error("loop:config", "yawspeed_ff_rad_s must be a finite real double scalar.");
    end
end

function checkVector(x, n, name)
    if ~isa(x, "double") || ~isreal(x) || ~isequal(size(x), [n 1]) || ~all(isfinite(x))
        error("loop:config", "%s must be a finite real %dx1 double.", name, n);
    end
end
