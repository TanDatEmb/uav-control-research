function file = build_first_flight_model(folder)
%BUILD_FIRST_FLIGHT_MODEL Build models/uav_first_flight.slx: the only source of the model (issue #56, Owner Q8).
%   file = build_first_flight_model() builds the model and returns models/uav_first_flight.slx. The committed file is
%   replaced only when the canonical dump of the build differs from it (a rebuild of an unchanged script leaves
%   `git status` clean, issue #108). The committed .slx is a generated file for the GUI:
%   every change goes through this script and a rebuild, never a hand edit (AGENTS.md).
%   file = build_first_flight_model(folder) always builds into that folder (tests/modelEquivalenceTest.m compares the
%   canonical dump of such a build with the committed model, tools/model_dump.m).
%   Needs the project open (bus types from model_data.sldd, ADR-0001 D7).
%
%   Fixed-step discrete, base 0.25 ms, SingleTasking (ADR-0001 D6 as amended by #56); the model has no continuous
%   states (RK4 lives in plant.rk4Step). Every block runs the same src/ function as tools/run_loop.m, in the same
%   order and with the same delays:
%     G0 0.25 ms  rotor_environment -> rotor (propulsion.rotorArrayStep, persistent state) -> wrench_sum (with
%                 external_wrench: constant plus events, plant.externalWrench) -> rigid_body
%                 (plant.rk4Step with contact); x_k from the Unit Delay x_k; the wrench of the previous step
%                 (Unit Delays force_prev, torque_prev) for the estimator's state derivative.
%     G1 2 ms     estimator (plant.truthTopics, estimator.truthToEstimate), rate_control (reset when disarmed,
%                 ctrl.rateControl, alloc.allocate, alloc.motorOutput, ctrl.saturationFlags); Unit Delays on
%                 actuator_outputs (the command delay), on the saturation flags and on the allocator thrust.
%     G2 4 ms     attitude_control.
%     G3 20 ms    flight_sequencer, takeoff, position_control, land_detector; Unit Delay land_delay (every reader
%                 sees vehicle_land_detected one 20 ms tick late).
%   Without a flight sequence (p.sequence false) the same blocks start in the air, as run_loop: flight_sequencer gives the
%   position timeline p.air and stays armed, takeoff reports flight, land_detector keeps its initial output, and with
%   p.position_loop false position_control passes on the attitude timeline. p is constant, so only one branch is compiled.
%   Rate crossings: fast to slow with data integrity and deterministic transfer (zero-order hold at the slow hit,
%   no delay); slow to fast with neither (zero-order hold, no delay: in SingleTasking the slow block runs first at a
%   shared hit). Automatic Rate Transition insertion is off. Parameters p and initial conditions ic live in the model
%   workspace, filled by models.firstFlightSetup when the model loads; no literal in a Constant block or a
%   MATLAB Function body (ADR-0001 D7).
    root = fileparts(fileparts(mfilename("fullpath")));
    name = "uav_first_flight";
    if nargin >= 1
        file = buildModel(root, folder);
        return
    end
    % Default target: build in a scratch folder and replace the committed file only when the canonical dump differs,
    % because every save writes different bytes (time stamps) and would dirty `git status` for an unchanged model (#108).
    file = fullfile(root, "models", name + ".slx");
    scratch = tempname;
    mkdir(scratch);
    cleanScratch = onCleanup(@() rmdir(scratch, "s"));
    built = buildModel(root, scratch);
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

function file = buildModel(root, folder)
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
        "UnitsInconsistencyMsg", "none");   % ICD units such as "-" are not in the Simulink unit database
    workspace = get_param(name, "ModelWorkspace");
    workspace.DataSource = "MATLAB Code";
    workspace.MATLABCode = '[p, ic] = models.firstFlightSetup();   % parameters and initial conditions (issue #56)';
    workspace.reload();

    m = name + "/";
    % G0 0.25 ms: rotor group and plant ------------------------------------------------------------------------------
    unitDelay(m + "x_k", "ic.x0", "p.dt0");
    fn(m + "rotor_environment", "p.dt0", ["x"], ["rotor_environment", "Bus: RotorEnvironment"], false, [ ...
        "function rotor_environment = rotor_environment_step(x)"
        "rotor_environment = plant.rotorEnvironment(x, p.wind_ned_m_s, p.air_density_kg_m3, p.ground_z_ned_m);"
        "end"]);
    fn(m + "rotor", "p.dt0", ["actuator_outputs", "rotor_environment", "power_bus"], ...
        ["rotor_wrench", "Bus: RotorWrench"; "rotor_telemetry", "Bus: RotorTelemetry"], true, [ ...
        "function [rotor_wrench, rotor_telemetry] = rotor_step(actuator_outputs, rotor_environment, power_bus)"
        "% ADR-0005 D33 fallback A: one block over propulsion.rotorArrayStep, state of all 12 slots held here."
        "persistent s"
        "if isempty(s)"
        "    s = ic.rotor;"
        "end"
        "[rotor_wrench, rotor_telemetry, s] = propulsion.rotorArrayStep(actuator_outputs.output, s, rotor_environment, ..."
        "    power_bus, p.rotor, p.propulsion, p.dt0);"
        "end"]);
    constant(m + "power_bus", "p.power", "Bus: PowerBus");
    constant(m + "mass_properties", "p.mass_properties", "Bus: MassProperties");
    constant(m + "body_aero", "p.body_aero", "Bus: ExternalWrench");
    add_block("simulink/Sources/Digital Clock", m + "clock_g0", "SampleTime", "p.dt0");
    fn(m + "external_wrench", "p.dt0", ["t"], ["external_wrench", "Bus: ExternalWrench"], false, [ ...
        "function external_wrench = external_wrench_step(t)"
        "external_wrench = plant.externalWrench(p.external_wrench, p.wrench_events, round(t / p.dt0));"
        "end"]);
    fn(m + "wrench_sum", "p.dt0", ["rotor_wrench", "body_aero", "external_wrench"], ...
        ["force_frd_n", ""; "torque_frd_nm", ""], false, [ ...
        "function [force_frd_n, torque_frd_nm] = wrench_sum_step(rotor_wrench, body_aero, external_wrench)"
        "[force_frd_n, torque_frd_nm] = plant.wrenchSum(rotor_wrench, p.rotor, body_aero, external_wrench);"
        "end"]);
    fn(m + "rigid_body", "p.dt0", ["x", "force_frd_n", "torque_frd_nm", "mass_properties"], ["x_next", ""], false, [ ...
        "function x_next = rigid_body_step(x, force_frd_n, torque_frd_nm, mass_properties)"
        "vehicle = plant.withMassProperties(p.vehicle, mass_properties);   % true mass and inertia (ADR-0006 D57)"
        "x_next = plant.rk4Step(x, force_frd_n, torque_frd_nm, p.dt0, vehicle, p.contact);"
        "end"]);
    unitDelay(m + "force_prev", "ic.force", "p.dt0");
    unitDelay(m + "torque_prev", "ic.torque", "p.dt0");

    % G1 2 ms: estimator, rate control, allocation, output stage ------------------------------------------------------
    add_block("simulink/Sources/Digital Clock", m + "clock_g1", "SampleTime", "p.dt1");
    fn(m + "estimator", "p.dt1", ["x", "force_frd_n", "torque_frd_nm", "t", "mass_properties"], ...
        ["vehicle_local_position", "Bus: VehicleLocalPosition"; "vehicle_attitude", "Bus: VehicleAttitude"; ...
        "vehicle_angular_velocity", "Bus: VehicleAngularVelocity"; "vehicle_acceleration", "Bus: VehicleAcceleration"; ...
        "in_contact", "boolean"], true, [ ...
        "function [vehicle_local_position, vehicle_attitude, vehicle_angular_velocity, vehicle_acceleration, in_contact] = ..."
        "    estimator_step(x, force_frd_n, torque_frd_nm, t, mass_properties)"
        "% Truth at the start of the tick; force and torque: the wrench of the latest G0 step (as tools/run_loop.m)."
        "persistent s"
        "if isempty(s)"
        "    s = ic.est;"
        "end"
        "[contact_force, contact_torque] = plant.contactWrench(x, p.contact);"
        "in_contact = any(contact_force);"
        "dx = plant.rigidBodyDerivative(x, force_frd_n + contact_force, torque_frd_nm + contact_torque, ..."
        "    plant.withMassProperties(p.vehicle, mass_properties));"
        "[est, s] = estimator.truthToEstimate(plant.truthTopics(x, dx, t), s, p.est, p.dt1);"
        "vehicle_local_position = est.vehicle_local_position;"
        "vehicle_attitude = est.vehicle_attitude;"
        "vehicle_angular_velocity = est.vehicle_angular_velocity;"
        "vehicle_acceleration = est.vehicle_acceleration;"
        "end"]);
    fn(m + "rate_control", "p.dt1", ["vehicle_angular_velocity", "rates_sp", "vehicle_attitude_setpoint", ...
        "actuator_armed", "vehicle_land_detected", "sat_pos:boolean", "sat_neg:boolean"], ...
        ["torque_sp", ""; "thrust_sp", ""; "control", ""; "torque_setpoint_achieved", "boolean"; "unallocated_torque", ""; ...
        "actuator_motors", "Bus: ActuatorMotors"; "actuator_outputs", "Bus: ActuatorOutputs"; ...
        "sat_pos_next", "boolean"; "sat_neg_next", "boolean"; "rate_landed", "boolean"], true, [ ...
        "function [torque_sp, thrust_sp, control, torque_setpoint_achieved, unallocated_torque, actuator_motors, ..."
        "    actuator_outputs, sat_pos_next, sat_neg_next, rate_landed] = rate_control_step(vehicle_angular_velocity, ..."
        "    rates_sp, ..."
        "    vehicle_attitude_setpoint, actuator_armed, vehicle_land_detected, sat_pos, sat_neg)"
        "persistent s"
        "if isempty(s)"
        "    s = ic.rate;"
        "end"
        "armed = actuator_armed.armed;"
        "if ~armed"
        "    s = ctrl.rateControlResetIntegral(s);"
        "end"
        "landed = vehicle_land_detected.maybe_landed || vehicle_land_detected.landed;"
        "[torque_sp, s] = ctrl.rateControl(rates_sp, vehicle_angular_velocity.xyz, vehicle_angular_velocity.xyz_derivative, ..."
        "    ~armed || landed, sat_pos, sat_neg, s, p.gains, p.dt1);"
        "thrust_sp = vehicle_attitude_setpoint.thrust_body;"
        "[control, status] = alloc.allocate(torque_sp, thrust_sp, p.M, p.alloc);"
        "[actuator_motors, actuator_outputs] = alloc.motorOutput(control, armed, p.alloc);"
        "[sat_pos_next, sat_neg_next] = ctrl.saturationFlags(status.unallocated_torque, status.torque_setpoint_achieved);"
        "torque_setpoint_achieved = status.torque_setpoint_achieved;"
        "unallocated_torque = status.unallocated_torque;"
        "rate_landed = landed;"
        "end"]);
    unitDelay(m + "cmd_delay", "ic.actuator_outputs", "p.dt1");
    unitDelay(m + "sat_pos_delay", "ic.sat_pos", "p.dt1");
    unitDelay(m + "sat_neg_delay", "ic.sat_neg", "p.dt1");
    unitDelay(m + "thrust_delay", "ic.thrust_g1", "p.dt1");

    % G2 4 ms: attitude control ----------------------------------------------------------------------------------------
    fn(m + "attitude_control", "p.dt2", ["vehicle_attitude", "vehicle_attitude_setpoint"], ["rates_sp", ""], true, [ ...
        "function rates_sp = attitude_control_step(vehicle_attitude, vehicle_attitude_setpoint)"
        "persistent s"
        "if isempty(s)"
        "    s = ic.att;"
        "end"
        "[rates_sp, s] = ctrl.attitudeControl(vehicle_attitude.q, vehicle_attitude_setpoint.q_d, ..."
        "    vehicle_attitude_setpoint.yaw_sp_move_rate, s, p.gains, p.dt2);"
        "end"]);

    % G3 20 ms: flight sequence, takeoff, position control, land detector ----------------------------------------------
    fn(m + "flight_sequencer", "p.dt3", ["vehicle_local_position", "vehicle_land_detected"], ...
        ["trajectory_setpoint", "Bus: TrajectorySetpoint"; "actuator_armed", "Bus: ActuatorArmed"; ...
        "sequence_taken_off", "boolean"; "sequence_disarmed", "boolean"], true, [ ...
        "function [trajectory_setpoint, actuator_armed, sequence_taken_off, sequence_disarmed] = flight_sequencer_step(..."
        "    vehicle_local_position, vehicle_land_detected)"
        "persistent s"
        "if p.sequence"
        "    if isempty(s)"
        "        s = ic.seq;"
        "    end"
        "    [trajectory_setpoint, actuator_armed, s] = ctrl.flightSequencer(vehicle_local_position, vehicle_land_detected, s, ..."
        "        p.pos, p.flight_sequence);"
        "    sequence_taken_off = s.taken_off;"
        "    sequence_disarmed = s.disarm.state;"
        "else"
        "    [trajectory_setpoint, actuator_armed] = models.airTrajectory(vehicle_local_position.timestamp, p.air);"
        "    sequence_taken_off = false;"
        "    sequence_disarmed = false;"
        "end"
        "end"]);
    fn(m + "takeoff", "p.dt3", ["actuator_armed", "vehicle_land_detected", "trajectory_setpoint", "vehicle_local_position"], ...
        ["takeoff_status", "Bus: TakeoffStatus"; "speed_up", ""], true, [ ...
        "function [takeoff_status, speed_up] = takeoff_step(actuator_armed, vehicle_land_detected, trajectory_setpoint, ..."
        "    vehicle_local_position)"
        "persistent s"
        "if p.sequence"
        "    if isempty(s)"
        "        s = ic.tko;"
        "    end"
        "    [takeoff_status, speed_up, s] = ctrl.takeoffStep(actuator_armed.armed, vehicle_land_detected.landed, ..."
        "        trajectory_setpoint, vehicle_local_position, s, p.pos, p.dt3);"
        "else"
        "    takeoff_status = struct('timestamp', vehicle_local_position.timestamp, 'takeoff_state', uint8(5));   % flight"
        "    speed_up = p.pos.MPC_Z_VEL_MAX_UP;"
        "end"
        "end"]);
    fn(m + "position_control", "p.dt3", ["vehicle_local_position", "trajectory_setpoint", "takeoff_status", "speed_up", ...
        "vehicle_land_detected"], ["vehicle_attitude_setpoint", "Bus: VehicleAttitudeSetpoint"; "vel_sp", ""], true, [ ...
        "function [vehicle_attitude_setpoint, vel_sp] = position_control_step(vehicle_local_position, trajectory_setpoint, ..."
        "    takeoff_status, speed_up, vehicle_land_detected)"
        "persistent s"
        "if p.position_loop"
        "    if isempty(s)"
        "        s = ic.pos;"
        "    end"
        "    [vehicle_attitude_setpoint, position_sp, ~, s] = ctrl.positionControl(vehicle_local_position, trajectory_setpoint, ..."
        "        takeoff_status.takeoff_state, speed_up, vehicle_land_detected.ground_contact, p.hover_thrust, s, p.pos, p.dt3);"
        "    vel_sp = [position_sp.vx; position_sp.vy; position_sp.vz];"
        "else"
        "    vehicle_attitude_setpoint = models.airAttitude(vehicle_local_position.timestamp, p.air);"
        "    vel_sp = zeros(3, 1);"
        "end"
        "end"]);
    fn(m + "land_detector", "p.dt3", ["vehicle_local_position", "vehicle_angular_velocity", "vehicle_acceleration", ...
        "thrust_sp", "trajectory_setpoint", "actuator_armed"], ["vehicle_land_detected", "Bus: VehicleLandDetected"], true, [ ...
        "function vehicle_land_detected = land_detector_step(vehicle_local_position, vehicle_angular_velocity, ..."
        "    vehicle_acceleration, thrust_sp, trajectory_setpoint, actuator_armed)"
        "% thrust_sp: the allocator thrust of the latest G1 tick before this one (Unit Delay thrust_delay)."
        "persistent s"
        "if p.sequence"
        "    if isempty(s)"
        "        s = ic.land;"
        "    end"
        "    thrust = struct('timestamp', vehicle_local_position.timestamp, 'timestamp_sample', vehicle_local_position.timestamp, ..."
        "        'xyz', thrust_sp);"
        "    [vehicle_land_detected, s] = ctrl.landDetector(vehicle_local_position, vehicle_angular_velocity, ..."
        "        vehicle_acceleration, thrust, trajectory_setpoint, actuator_armed.armed, p.hover_thrust, s, p.pos);"
        "else"
        "    vehicle_land_detected = ic.land_detected;"
        "end"
        "end"]);
    unitDelay(m + "land_delay", "ic.land_detected", "p.dt3");

    % Rate Transitions: one per crossing (docs: PR of #56, rate-crossing table) ---------------------------------------
    fastToSlow(m + "rt_x_g1", "p.dt1");
    fastToSlow(m + "rt_force_g1", "p.dt1");
    fastToSlow(m + "rt_torque_g1", "p.dt1");
    fastToSlow(m + "rt_attitude_g2", "p.dt2");
    fastToSlow(m + "rt_local_position_g3", "p.dt3");
    fastToSlow(m + "rt_angular_velocity_g3", "p.dt3");
    fastToSlow(m + "rt_acceleration_g3", "p.dt3");
    fastToSlow(m + "rt_thrust_g3", "p.dt3");
    slowToFast(m + "rt_cmd_g0", "p.dt0");
    slowToFast(m + "rt_rates_sp_g1", "p.dt1");
    slowToFast(m + "rt_attitude_sp_g2", "p.dt2");
    slowToFast(m + "rt_attitude_sp_g1", "p.dt1");
    slowToFast(m + "rt_armed_g1", "p.dt1");
    slowToFast(m + "rt_land_detected_g1", "p.dt1");

    % Wiring ----------------------------------------------------------------------------------------------------------
    wire = @(src, dst) add_line(name, src, dst, "autorouting", "smart");
    wire("x_k/1", "rotor_environment/1");
    wire("x_k/1", "rigid_body/1");
    wire("x_k/1", "rt_x_g1/1");
    wire("mass_properties/1", "rigid_body/4");
    wire("rigid_body/1", "x_k/1");
    wire("rt_cmd_g0/1", "rotor/1");
    wire("rotor_environment/1", "rotor/2");
    wire("power_bus/1", "rotor/3");
    wire("rotor/1", "wrench_sum/1");
    wire("body_aero/1", "wrench_sum/2");
    wire("clock_g0/1", "external_wrench/1");
    wire("external_wrench/1", "wrench_sum/3");
    wire("wrench_sum/1", "rigid_body/2");
    wire("wrench_sum/2", "rigid_body/3");
    wire("wrench_sum/1", "force_prev/1");
    wire("wrench_sum/2", "torque_prev/1");
    wire("force_prev/1", "rt_force_g1/1");
    wire("torque_prev/1", "rt_torque_g1/1");

    wire("rt_x_g1/1", "estimator/1");
    wire("rt_force_g1/1", "estimator/2");
    wire("rt_torque_g1/1", "estimator/3");
    wire("clock_g1/1", "estimator/4");
    wire("mass_properties/1", "estimator/5");
    wire("estimator/2", "rt_attitude_g2/1");
    wire("estimator/1", "rt_local_position_g3/1");
    wire("estimator/3", "rt_angular_velocity_g3/1");
    wire("estimator/4", "rt_acceleration_g3/1");
    wire("estimator/3", "rate_control/1");
    wire("rt_rates_sp_g1/1", "rate_control/2");
    wire("rt_attitude_sp_g1/1", "rate_control/3");
    wire("rt_armed_g1/1", "rate_control/4");
    wire("rt_land_detected_g1/1", "rate_control/5");
    wire("sat_pos_delay/1", "rate_control/6");
    wire("sat_neg_delay/1", "rate_control/7");
    wire("rate_control/8", "sat_pos_delay/1");
    wire("rate_control/9", "sat_neg_delay/1");
    wire("rate_control/2", "thrust_delay/1");
    wire("thrust_delay/1", "rt_thrust_g3/1");
    wire("rate_control/7", "cmd_delay/1");
    wire("cmd_delay/1", "rt_cmd_g0/1");

    wire("rt_attitude_g2/1", "attitude_control/1");
    wire("rt_attitude_sp_g2/1", "attitude_control/2");
    wire("attitude_control/1", "rt_rates_sp_g1/1");

    wire("rt_local_position_g3/1", "flight_sequencer/1");
    wire("land_delay/1", "flight_sequencer/2");
    wire("flight_sequencer/2", "takeoff/1");
    wire("land_delay/1", "takeoff/2");
    wire("flight_sequencer/1", "takeoff/3");
    wire("rt_local_position_g3/1", "takeoff/4");
    wire("rt_local_position_g3/1", "position_control/1");
    wire("flight_sequencer/1", "position_control/2");
    wire("takeoff/1", "position_control/3");
    wire("takeoff/2", "position_control/4");
    wire("land_delay/1", "position_control/5");
    wire("rt_local_position_g3/1", "land_detector/1");
    wire("rt_angular_velocity_g3/1", "land_detector/2");
    wire("rt_acceleration_g3/1", "land_detector/3");
    wire("rt_thrust_g3/1", "land_detector/4");
    wire("flight_sequencer/1", "land_detector/5");
    wire("flight_sequencer/2", "land_detector/6");
    wire("land_detector/1", "land_delay/1");
    wire("position_control/1", "rt_attitude_sp_g2/1");
    wire("position_control/1", "rt_attitude_sp_g1/1");
    wire("flight_sequencer/2", "rt_armed_g1/1");
    wire("land_delay/1", "rt_land_detected_g1/1");

    % Logging: every bus at its block output, the plant state and the applied command (run_flight reads these) ------
    logged = ["x_k", 1, "state"; "rt_cmd_g0", 1, "actuator_outputs_applied"; "rotor_environment", 1, "rotor_environment"; ...
        "rotor", 1, "rotor_wrench"; "rotor", 2, "rotor_telemetry"; "wrench_sum", 1, "force_frd_n"; ...
        "wrench_sum", 2, "torque_frd_nm"; "power_bus", 1, "power_bus"; ...
        "mass_properties", 1, "mass_properties"; "external_wrench", 1, "external_wrench"; ...
        "estimator", 1, "vehicle_local_position"; "estimator", 2, "vehicle_attitude"; ...
        "estimator", 3, "vehicle_angular_velocity"; "estimator", 4, "vehicle_acceleration"; "estimator", 5, "in_contact"; ...
        "rate_control", 1, "torque_sp"; "rate_control", 2, "thrust_sp"; "rate_control", 3, "control"; ...
        "rate_control", 4, "torque_setpoint_achieved"; "rate_control", 5, "unallocated_torque"; ...
        "rate_control", 6, "actuator_motors"; "rate_control", 7, "actuator_outputs"; ...
        "rate_control", 10, "rate_landed"; "flight_sequencer", 3, "sequence_taken_off"; ...
        "flight_sequencer", 4, "sequence_disarmed"; ...
        "attitude_control", 1, "rates_sp"; "flight_sequencer", 1, "trajectory_setpoint"; ...
        "flight_sequencer", 2, "actuator_armed"; "takeoff", 1, "takeoff_status"; ...
        "position_control", 1, "vehicle_attitude_setpoint"; "position_control", 2, "vel_sp"; ...
        "land_detector", 1, "vehicle_land_detected"];
    for k = 1:size(logged, 1)
        ports = get_param(m + logged(k, 1), "PortHandles");
        port = ports.Outport(str2double(logged(k, 2)));
        set_param(port, "DataLogging", "on", "DataLoggingNameMode", "Custom", "DataLoggingName", logged(k, 3));
        if get_param(port, "Line") == -1   % logged only: end the signal in a Terminator
            add_block("simulink/Sinks/Terminator", m + "log_" + logged(k, 3));
            wire(logged(k, 1) + "/" + logged(k, 2), "log_" + logged(k, 3) + "/1");
        end
    end

    Simulink.BlockDiagram.arrangeSystem(name);
    save_system(name, file);
end

function fn(path, sampleTime, inputs, outputs, withIc, script)
    % MATLAB Function block: inputs inherit their type; outputs [name, type] ("" inherits); parameters p (and ic),
    % non-tunable (constants in the generated code).
    add_block("simulink/User-Defined Functions/MATLAB Function", path);
    chart = sfroot().find("-isa", "Stateflow.EMChart", "Path", char(path));
    chart.Script = char(join(script, newline));
    chart.ChartUpdate = "DISCRETE";
    chart.SampleTime = char(sampleTime);
    for k = 1:size(outputs, 1)
        if outputs(k, 2) ~= ""
            d = chart.find("-isa", "Stateflow.Data", "Scope", "Output", "Name", char(outputs(k, 1)));
            d.DataType = char(outputs(k, 2));
        end
    end
    parameters = "p";
    if withIc
        parameters(end + 1) = "ic";
    end
    for name = parameters
        d = chart.find("-isa", "Stateflow.Data", "Name", char(name));
        if isempty(d)
            d = Stateflow.Data(chart);
            d.Name = char(name);
        end
        d.Scope = "Parameter";
        d.Tunable = false;
    end
    assert(numel(chart.find("-isa", "Stateflow.Data", "Scope", "Input")) == numel(inputs), "inputs of " + path);
    ports = max(numel(inputs), size(outputs, 1));
    set_param(path, "Position", [0 0 300 max(60, 30 * ports)]);   % room for the port names (layout only)
    for k = 1:numel(inputs)   % "name:type" sets the type of an input
        parts = split(inputs(k), ":");
        if numel(parts) == 2
            d = chart.find("-isa", "Stateflow.Data", "Scope", "Input", "Name", char(parts(1)));
            d.DataType = char(parts(2));
        end
    end
end

function unitDelay(path, initial, sampleTime)
    add_block("simulink/Discrete/Unit Delay", path, "InitialCondition", initial, "SampleTime", sampleTime);
end

function constant(path, value, type)
    add_block("simulink/Sources/Constant", path, "Value", value, "OutDataTypeStr", type, "SampleTime", "inf");
end

function fastToSlow(path, sampleTime)
    % Zero-order hold at the slow hit, no delay (data integrity and deterministic transfer on). X0 is never read: the
    % destination's first hit is at t = 0 with the source's (SingleTasking); tests/modelEquivalenceTest.m checks it.
    add_block("simulink/Signal Attributes/Rate Transition", path, "Integrity", "on", "Deterministic", "on", ...
        "X0", "0", "OutPortSampleTime", sampleTime);
end

function slowToFast(path, sampleTime)
    % Zero-order hold, no delay: in SingleTasking the slow block runs first at a shared hit. With data integrity on,
    % a slow-to-fast Rate Transition would add one slow period of delay (measured, tests/modelEquivalenceTest.m).
    % X0 is never read (no buffer: the output is the input of the latest slow hit, the first one at t = 0).
    add_block("simulink/Signal Attributes/Rate Transition", path, "Integrity", "off", "Deterministic", "off", ...
        "X0", "0", "OutPortSampleTime", sampleTime);
end
