function file = build_first_flight_model(folder)
%BUILD_FIRST_FLIGHT_MODEL Build models/uav_first_flight.slx: the only source of the model (issue #56, Owner Q8).
%   file = build_first_flight_model() builds the model and returns models/uav_first_flight.slx. The committed file is
%   replaced only when the canonical dump of the build differs from it (a rebuild of an unchanged script leaves
%   `git status` clean, issue #108). The dump holds no positions: after a layout-only change delete the .slx first.
%   The committed .slx is a generated file for the GUI:
%   every change goes through this script and a rebuild, never a hand edit (AGENTS.md).
%   file = build_first_flight_model(folder) always builds into that folder (tests/modelEquivalenceTest.m compares the
%   canonical dump of such a build with the committed model, tools/model_dump.m).
%   Needs the project open (bus types from model_data.sldd, ADR-0001 D7).
%
%   Fixed-step discrete, base 0.25 ms, SingleTasking (ADR-0001 D6 as amended by #56); the model has no continuous
%   states (RK4 lives in plant.rk4Step). Every block runs the same src/ function as tools/run_loop.m, in the same
%   order and with the same delays. Layers (ADR-0006 D43 to D47, #97): top level, one subsystem per rate group, blocks.
%   All subsystems are virtual, so they do not change the execution order, but for the Variant Subsystems of the swappable
%   parts (ADR-0006 D77, #152; now propeller_aero) and their choices.
%     scenario      mass_properties_l0; g0: clock_g0, external_wrench_events (constant wrench plus events).
%     vehicle       g0 0.25 ms: x_delay (state x_k), rotor_environment_step, battery, body_aero_l0, rotor_group (esc,
%                   motor_electrical, motor_mechanical, propeller_aero, hub_wrench, telemetry: the five stages of
%                   propulsion.rotorArrayStep plus its telemetry bus), wrench_sum, rigid_body (plant.rk4Step with
%                   contact), and the wrench of the previous step (force_delay, torque_delay).
%                   g1 2 ms: truth_publisher (plant.truthBuses).
%     flight_stack  g1 2 ms: estimator, mc_rate_control, control_allocator, output_stage; Unit Delays on
%                   actuator_outputs (the command delay), the saturation flags and the thrust setpoint.
%                   g2 4 ms: mc_att_control. g3 20 ms: flight_sequencer, takeoff, mc_pos_control, land_detector;
%                   land_delay (every reader sees vehicle_land_detected one 20 ms tick late).
%     logging       ends every logged signal; the logging itself is set at the port that produces the signal
%                   (the motor command as the rotors see it: at its Rate Transition in vehicle/g0).
%   buildModel holds the block rows; route draws the lines, the boundary ports and the Rate Transitions from the signal
%   names, so a new block is one row and no hand-placed line.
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
        "UnitsInconsistencyMsg", "warning");
    % Overlays (ADR-0006 D78 rules 4 and 5): colour means rate; port types show the bus name; units shown.
    set_param(name, "SampleTimeColors", "on", "SampleTimeAnnotations", "off", "ShowPortDataTypes", "on", ...
        "PortDataTypeDisplayFormat", "AliasTypeOnly", "ShowPortUnits", "on", "ShowLineDimensions", "off", ...
        "ShowStorageClass", "off", "ShowDesignRanges", "off", "ShowAllPropagatedSignalLabels", "off");
    workspace = get_param(name, "ModelWorkspace");
    workspace.DataSource = "MATLAB Code";
    workspace.MATLABCode = '[p, ic] = models.firstFlightSetup();   % parameters and initial conditions (issue #56)';
    workspace.reload();

    % Blocks: one row per block with its place (top level, rate group, group), inputs and outputs by signal name.
    % route() creates every port, line and Rate Transition from these names.
    signals = dictionary(string.empty, struct("scope", {}, "source", {}, "constant", {}, "type", {}));
    m = struct("name", name, "signals", signals, "made", containers.Map("KeyType", "char", "ValueType", "char"));
    readers = cell(0, 3);   % scope, block, input signals
    periods = dictionary(["g0", "g1", "g2", "g3"], ["0.25 ms", "2 ms", "4 ms", "20 ms"]);
    level = "level: p.propulsion.level.";
    icons = dictionary( ...
        "external_wrench_events", "External force and moment:\nconstant and events", ...
        "rotor_environment_step", "Air seen by the rotors", ...
        "esc", "ESC: command to speed reference\n" + level + "esc", ...
        "motor_electrical", "Motor: current and voltage\n" + level + "motor", ...
        "motor_mechanical", "Motor: shaft speed\n" + level + "motor", ...
        "propeller_aero", "Propeller: thrust, torque, drag", ...
        "hub_wrench", "Force and moment at each hub\n" + level + "rotor_body", ...
        "telemetry", "Rotor telemetry bus", ...
        "wrench_sum", "Sum of forces and moments", ...
        "rigid_body", "Rigid body, RK4\nwith ground contact", ...
        "truth_publisher", "Truth topics", ...
        "estimator", "Truth to estimate\n(no sensor model yet)", ...
        "mc_rate_control", "Rate control", ...
        "control_allocator", "Control allocation", ...
        "output_stage", "Motor output", ...
        "mc_att_control", "Attitude control", ...
        "flight_sequencer", "Flight sequence", ...
        "takeoff", "Takeoff ramp", ...
        "mc_pos_control", "Position control", ...
        "land_detector", "Land detector");

    % scenario ----------------------------------------------------------------------------------------------------------
    constant("scenario", "mass_properties_l0", "p.mass_properties", "Bus: MassProperties", "mass_properties");
    digitalClock("scenario/g0", "clock_g0", "time_plant_s");
    fn("scenario/g0", "external_wrench_events", "time_plant_s", ["external_wrench", "Bus: ExternalWrench"], false, [ ...
        "function external_wrench = external_wrench_step(t)"
        "external_wrench = plant.externalWrench(p.external_wrench, p.wrench_events, round(t / p.dt0));"
        "end"]);

    % vehicle, G0 0.25 ms: rotor group and plant --------------------------------------------------------------------------
    unitDelay("vehicle/g0", "x_delay", "x_next", "x_k", "", "ic.x0");
    fn("vehicle/g0", "rotor_environment_step", "x_k", ["rotor_environment", "Bus: RotorEnvironment"], false, [ ...
        "function rotor_environment = rotor_environment_step(x)"
        "rotor_environment = plant.rotorEnvironment(x, p.wind_ned_m_s, p.air_density_kg_m3, p.ground_z_ned_m);"
        "end"]);
    constant("vehicle/g0", "battery", "p.power", "Bus: PowerBus", "power_bus");
    constant("vehicle/g0", "body_aero_l0", "p.body_aero", "Bus: ExternalWrench", "body_aero");
    rotor = "vehicle/g0/rotor_group";   % one block per physical step, each over the whole rotor array (ADR-0006 D76)
    fn(rotor, "esc", "actuator_outputs_prev", ["omega_ref_rad_s", ""; "esc_duty", ""], false, [ ...
        "function [omega_ref_rad_s, esc_duty] = esc_step(actuator_outputs)"
        "[omega_ref_rad_s, esc_duty] = propulsion.escStep(actuator_outputs.output, p.rotor, p.propulsion);"
        "end"]);
    fn(rotor, "motor_electrical", ["omega_ref_rad_s", "power_bus"], ["shaft_ref_rad_s", ""; "motor_current_a", ""; ...
        "battery_current_a", ""; "winding_temperature_degc", ""], true, [ ...
        "function [shaft_ref_rad_s, motor_current_a, battery_current_a, winding_temperature_degc] = motor_electrical_step(..."
        "    omega_ref_rad_s, power_bus)"
        "% gzLag has no electrical state: ic.rotor holds the constant winding temperature."
        "[shaft_ref_rad_s, motor_current_a, battery_current_a, winding_temperature_degc] = ..."
        "    propulsion.motorElectricalStep(omega_ref_rad_s, ic.rotor, power_bus, p.rotor, p.propulsion);"
        "end"]);
    fn(rotor, "motor_mechanical", "shaft_ref_rad_s", ["rotor_speed_rad_s", ""], true, [ ...
        "function rotor_speed_rad_s = motor_mechanical_step(shaft_ref_rad_s)"
        "persistent s"
        "if isempty(s)"
        "    s = ic.rotor;"
        "end"
        "[rotor_speed_rad_s, s] = propulsion.motorMechanicalStep(shaft_ref_rad_s, s, p.rotor, p.propulsion, p.dt0);"
        "end"]);
    swappable(rotor, "propeller_aero", "propeller", ["rotor_speed_rad_s", "rotor_environment"], ["propeller_thrust_n", ""; ...
        "rotor_torque_nm", ""; "rotor_drag_frd_n", ""; "rotor_rolling_frd_nm", ""; "propeller_model_valid", "boolean"], [ ...
        "function [propeller_thrust_n, rotor_torque_nm, rotor_drag_frd_n, rotor_rolling_frd_nm, propeller_model_valid] = ..."
        "    propeller_aero_step(rotor_speed_rad_s, rotor_environment)"
        "p_propulsion = p.propulsion;"
        "p_propulsion.level.propeller = propulsion.PropellerModel.<member>;   % level of this choice (ADR-0006 D77 rule 5)"
        "[propeller_thrust_n, rotor_torque_nm, rotor_drag_frd_n, rotor_rolling_frd_nm, propeller_model_valid] = ..."
        "    propulsion.propellerStep(rotor_speed_rad_s, rotor_environment, p.rotor, p_propulsion);"
        "end"]);
    fn(rotor, "hub_wrench", ["propeller_thrust_n", "rotor_torque_nm", "rotor_drag_frd_n", "rotor_rolling_frd_nm"], ...
        ["rotor_wrench", "Bus: RotorWrench"], false, [ ...
        "function rotor_wrench = hub_wrench_step(propeller_thrust_n, rotor_torque_nm, rotor_drag_frd_n, rotor_rolling_frd_nm)"
        "rotor_wrench = propulsion.hubWrench(propeller_thrust_n, rotor_torque_nm, rotor_drag_frd_n, rotor_rolling_frd_nm, ..."
        "    p.rotor, p.propulsion);"
        "end"]);
    fn(rotor, "telemetry", ["rotor_speed_rad_s", "propeller_thrust_n", "motor_current_a", "battery_current_a", "esc_duty", ...
        "winding_temperature_degc", "propeller_model_valid"], ["rotor_telemetry", "Bus: RotorTelemetry"], false, [ ...
        "function rotor_telemetry = telemetry_step(rotor_speed_rad_s, propeller_thrust_n, motor_current_a, battery_current_a, ..."
        "    esc_duty, winding_temperature_degc, propeller_model_valid)"
        "rotor_telemetry = struct('rotor_speed_rad_s', rotor_speed_rad_s, 'rotor_thrust_n', propeller_thrust_n, ..."
        "    'motor_current_a', motor_current_a, 'battery_current_a', battery_current_a, 'esc_duty', esc_duty, ..."
        "    'winding_temperature_degc', winding_temperature_degc, 'propeller_model_valid', propeller_model_valid);"
        "end"]);
    fn("vehicle/g0", "wrench_sum", ["rotor_wrench", "body_aero", "external_wrench"], ...
        ["force_frd_n", ""; "torque_frd_nm", ""], false, [ ...
        "function [force_frd_n, torque_frd_nm] = wrench_sum_step(rotor_wrench, body_aero, external_wrench)"
        "[force_frd_n, torque_frd_nm] = plant.wrenchSum(rotor_wrench, p.rotor, body_aero, external_wrench);"
        "end"]);
    fn("vehicle/g0", "rigid_body", ["x_k", "force_frd_n", "torque_frd_nm", "mass_properties"], ["x_next", ""], false, [ ...
        "function x_next = rigid_body_step(x, force_frd_n, torque_frd_nm, mass_properties)"
        "vehicle = plant.withMassProperties(p.vehicle, mass_properties);   % true mass and inertia (ADR-0006 D57)"
        "x_next = plant.rk4Step(x, force_frd_n, torque_frd_nm, p.dt0, vehicle, p.contact);"
        "end"]);
    unitDelay("vehicle/g0", "force_delay", "force_frd_n", "force_frd_n_prev", "", "ic.force");
    unitDelay("vehicle/g0", "torque_delay", "torque_frd_nm", "torque_frd_nm_prev", "", "ic.torque");

    % vehicle, G1 2 ms: truth at the start of the tick (ADR-0006 D47) -----------------------------------------------------
    digitalClock("vehicle/g1", "clock_g1", "time_inner_loop_s");
    fn("vehicle/g1", "truth_publisher", ["x_k", "force_frd_n_prev", "torque_frd_nm_prev", "time_inner_loop_s", "mass_properties"], ...
        ["vehicle_local_position_groundtruth", "Bus: VehicleLocalPosition"; ...
        "vehicle_attitude_groundtruth", "Bus: VehicleAttitude"; ...
        "vehicle_angular_velocity_groundtruth", "Bus: VehicleAngularVelocity"; "in_contact", "boolean"], false, [ ...
        "function [vehicle_local_position_groundtruth, vehicle_attitude_groundtruth, ..."
        "    vehicle_angular_velocity_groundtruth, in_contact] = truth_publisher_step(x, force_frd_n, torque_frd_nm, t, ..."
        "    mass_properties)"
        "% force and torque: the wrench of the latest G0 step (as tools/run_loop.m)."
        "[contact_force, contact_torque] = plant.contactWrench(x, p.contact);"
        "in_contact = any(contact_force);"
        "dx = plant.rigidBodyDerivative(x, force_frd_n + contact_force, torque_frd_nm + contact_torque, ..."
        "    plant.withMassProperties(p.vehicle, mass_properties));"
        "[vehicle_local_position_groundtruth, vehicle_attitude_groundtruth, vehicle_angular_velocity_groundtruth] = ..."
        "    plant.truthBuses(plant.truthTopics(x, dx, t));"
        "end"]);

    % flight_stack, G1 2 ms -------------------------------------------------------------------------------------------------
    fn("flight_stack/g1", "estimator", ["vehicle_local_position_groundtruth", "vehicle_attitude_groundtruth", ...
        "vehicle_angular_velocity_groundtruth"], ...
        ["vehicle_local_position", "Bus: VehicleLocalPosition"; "vehicle_attitude", "Bus: VehicleAttitude"; ...
        "vehicle_angular_velocity", "Bus: VehicleAngularVelocity"; "vehicle_acceleration", "Bus: VehicleAcceleration"], true, [ ...
        "function [vehicle_local_position, vehicle_attitude, vehicle_angular_velocity, vehicle_acceleration] = estimator_step(..."
        "    vehicle_local_position_groundtruth, vehicle_attitude_groundtruth, vehicle_angular_velocity_groundtruth)"
        "persistent s"
        "if isempty(s)"
        "    s = ic.est;"
        "end"
        "gt = struct('vehicle_local_position_groundtruth', vehicle_local_position_groundtruth, ..."
        "    'vehicle_attitude_groundtruth', vehicle_attitude_groundtruth, ..."
        "    'vehicle_angular_velocity_groundtruth', vehicle_angular_velocity_groundtruth);"
        "[est, s] = estimator.truthToEstimate(gt, s, p.est, p.dt1);"
        "vehicle_local_position = est.vehicle_local_position;"
        "vehicle_attitude = est.vehicle_attitude;"
        "vehicle_angular_velocity = est.vehicle_angular_velocity;"
        "vehicle_acceleration = est.vehicle_acceleration;"
        "end"]);
    fn("flight_stack/g1", "mc_rate_control", ["vehicle_angular_velocity", "rates_sp", "vehicle_attitude_setpoint", ...
        "actuator_armed", "vehicle_land_detected_prev", "sat_pos_prev:boolean", "sat_neg_prev:boolean"], ...
        ["torque_sp", ""; "thrust_sp", ""; "rate_landed", "boolean"], true, [ ...
        "function [torque_sp, thrust_sp, rate_landed] = mc_rate_control_step(vehicle_angular_velocity, rates_sp, ..."
        "    vehicle_attitude_setpoint, actuator_armed, vehicle_land_detected_prev, sat_pos_prev, sat_neg_prev)"
        "persistent s"
        "if isempty(s)"
        "    s = ic.rate;"
        "end"
        "armed = actuator_armed.armed;"
        "if ~armed"
        "    s = ctrl.rateControlResetIntegral(s);"
        "end"
        "rate_landed = vehicle_land_detected_prev.maybe_landed || vehicle_land_detected_prev.landed;"
        "[torque_sp, s] = ctrl.rateControl(rates_sp, vehicle_angular_velocity.xyz, vehicle_angular_velocity.xyz_derivative, ..."
        "    ~armed || rate_landed, sat_pos_prev, sat_neg_prev, s, p.gains, p.dt1);"
        "thrust_sp = vehicle_attitude_setpoint.thrust_body;"
        "end"]);
    fn("flight_stack/g1", "control_allocator", ["torque_sp", "thrust_sp"], ["control", ""; ...
        "torque_setpoint_achieved", "boolean"; "unallocated_torque", ""; "sat_pos", "boolean"; "sat_neg", "boolean"], false, [ ...
        "function [control, torque_setpoint_achieved, unallocated_torque, sat_pos, sat_neg] = control_allocator_step(..."
        "    torque_sp, thrust_sp)"
        "[control, status] = alloc.allocate(torque_sp, thrust_sp, p.M, p.alloc);"
        "torque_setpoint_achieved = status.torque_setpoint_achieved;"
        "unallocated_torque = status.unallocated_torque;"
        "[sat_pos, sat_neg] = ctrl.saturationFlags(status.unallocated_torque, status.torque_setpoint_achieved);"
        "end"]);
    fn("flight_stack/g1", "output_stage", ["control", "actuator_armed"], ["actuator_motors", "Bus: ActuatorMotors"; ...
        "actuator_outputs", "Bus: ActuatorOutputs"], false, [ ...
        "function [actuator_motors, actuator_outputs] = output_stage_step(control, actuator_armed)"
        "[actuator_motors, actuator_outputs] = alloc.motorOutput(control, actuator_armed.armed, p.alloc);"
        "end"]);
    unitDelay("flight_stack/g1", "cmd_delay", "actuator_outputs", "actuator_outputs_prev", "Bus: ActuatorOutputs", ...
        "ic.actuator_outputs");
    unitDelay("flight_stack/g1", "sat_pos_delay", "sat_pos", "sat_pos_prev", "", "ic.sat_pos");
    unitDelay("flight_stack/g1", "sat_neg_delay", "sat_neg", "sat_neg_prev", "", "ic.sat_neg");
    unitDelay("flight_stack/g1", "thrust_delay", "thrust_sp", "thrust_sp_prev", "", "ic.thrust_g1");

    % flight_stack, G2 4 ms -------------------------------------------------------------------------------------------------
    fn("flight_stack/g2", "mc_att_control", ["vehicle_attitude", "vehicle_attitude_setpoint"], ["rates_sp", ""], true, [ ...
        "function rates_sp = mc_att_control_step(vehicle_attitude, vehicle_attitude_setpoint)"
        "persistent s"
        "if isempty(s)"
        "    s = ic.att;"
        "end"
        "[rates_sp, s] = ctrl.attitudeControl(vehicle_attitude.q, vehicle_attitude_setpoint.q_d, ..."
        "    vehicle_attitude_setpoint.yaw_sp_move_rate, s, p.gains, p.dt2);"
        "end"]);

    % flight_stack, G3 20 ms: flight sequence, takeoff, position control, land detector -----------------------------------
    fn("flight_stack/g3", "flight_sequencer", ["vehicle_local_position", "vehicle_land_detected_prev"], ...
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
    fn("flight_stack/g3", "takeoff", ["actuator_armed", "vehicle_land_detected_prev", "trajectory_setpoint", ...
        "vehicle_local_position"], ["takeoff_status", "Bus: TakeoffStatus"; "speed_up_m_s", ""], true, [ ...
        "function [takeoff_status, speed_up_m_s] = takeoff_step(actuator_armed, vehicle_land_detected, trajectory_setpoint, ..."
        "    vehicle_local_position)"
        "persistent s"
        "if p.sequence"
        "    if isempty(s)"
        "        s = ic.tko;"
        "    end"
        "    [takeoff_status, speed_up_m_s, s] = ctrl.takeoffStep(actuator_armed.armed, vehicle_land_detected.landed, ..."
        "        trajectory_setpoint, vehicle_local_position, s, p.pos, p.dt3);"
        "else"
        "    takeoff_status = struct('timestamp', vehicle_local_position.timestamp, 'takeoff_state', uint8(5));   % flight"
        "    speed_up_m_s = p.pos.MPC_Z_VEL_MAX_UP;"
        "end"
        "end"]);
    fn("flight_stack/g3", "mc_pos_control", ["vehicle_local_position", "trajectory_setpoint", "takeoff_status", ...
        "speed_up_m_s", "vehicle_land_detected_prev"], ["vehicle_attitude_setpoint", "Bus: VehicleAttitudeSetpoint"; ...
        "vel_sp", ""], true, [ ...
        "function [vehicle_attitude_setpoint, vel_sp] = mc_pos_control_step(vehicle_local_position, trajectory_setpoint, ..."
        "    takeoff_status, speed_up_m_s, vehicle_land_detected)"
        "persistent s"
        "if p.position_loop"
        "    if isempty(s)"
        "        s = ic.pos;"
        "    end"
        "    [vehicle_attitude_setpoint, position_sp, ~, s] = ctrl.positionControl(vehicle_local_position, trajectory_setpoint, ..."
        "        takeoff_status.takeoff_state, speed_up_m_s, vehicle_land_detected.ground_contact, p.hover_thrust, s, p.pos, p.dt3);"
        "    vel_sp = [position_sp.vx; position_sp.vy; position_sp.vz];"
        "else"
        "    vehicle_attitude_setpoint = models.airAttitude(vehicle_local_position.timestamp, p.air);"
        "    vel_sp = zeros(3, 1);"
        "end"
        "end"]);
    fn("flight_stack/g3", "land_detector", ["vehicle_local_position", "vehicle_angular_velocity", "vehicle_acceleration", ...
        "thrust_sp_prev", "trajectory_setpoint", "actuator_armed"], ["vehicle_land_detected", "Bus: VehicleLandDetected"], ...
        true, [ ...
        "function vehicle_land_detected = land_detector_step(vehicle_local_position, vehicle_angular_velocity, ..."
        "    vehicle_acceleration, thrust_sp_prev, trajectory_setpoint, actuator_armed)"
        "% thrust_sp_prev: the allocator thrust of the latest G1 tick before this one (Unit Delay thrust_delay)."
        "persistent s"
        "if p.sequence"
        "    if isempty(s)"
        "        s = ic.land;"
        "    end"
        "    thrust = struct('timestamp', vehicle_local_position.timestamp, 'timestamp_sample', vehicle_local_position.timestamp, ..."
        "        'xyz', thrust_sp_prev);"
        "    [vehicle_land_detected, s] = ctrl.landDetector(vehicle_local_position, vehicle_angular_velocity, ..."
        "        vehicle_acceleration, thrust, trajectory_setpoint, actuator_armed.armed, p.hover_thrust, s, p.pos);"
        "else"
        "    vehicle_land_detected = ic.land_detected;"
        "end"
        "end"]);
    unitDelay("flight_stack/g3", "land_delay", "vehicle_land_detected", "vehicle_land_detected_prev", ...
        "Bus: VehicleLandDetected", "ic.land_detected");

    % Lines: every input of every block, then every logged signal to the logging block ------------------------------------
    for r = 1:size(readers, 1)
        for k = 1:numel(readers{r, 3})
            connect(m, readers{r, 1}, readers{r, 3}(k), readers{r, 2} + "/" + k);
        end
    end
    % Logged signals: logged name = line name (D78 rule 7).
    logged = ["x_k", "rotor_environment", "rotor_wrench", "rotor_telemetry", "force_frd_n", "torque_frd_nm", ...
        "power_bus", "mass_properties", "external_wrench", "vehicle_local_position", "vehicle_attitude", ...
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
    save_system(name, file);

    % Block rows ----------------------------------------------------------------------------------------------------------
    function fn(scope, block, inputs, outputs, withIc, script)
        addFunction(scopePath(m, scope) + "/" + block, "p.dt" + extractAfter(rateGroup(scope), "g"), inputs, outputs, ...
            withIc, script);
        readers(end + 1, :) = {scope, block, extractBefore(inputs + ":", ":")};
        describe(scopePath(m, scope) + "/" + block, [icons(block), periods(rateGroup(scope))]);
        for q = 1:size(outputs, 1)
            produce(outputs(q, 1), scope, block + "/" + q, false, outputs(q, 2));
        end
    end

    function swappable(scope, block, part, inputs, outputs, script)
        % A Variant Subsystem on the selector variant_<part> with one choice per level (ADR-0006 D77). For the lines it is
        % one block. The script is that of the choice; <member> stands for its level.
        path = scopePath(m, scope) + "/" + block;
        members = reshape(string(enumeration(variant_sets().x500_L0.(part))), 1, []);
        variant_subsystem(path, inputs, outputs(:, 1)', [members; "variant_" + part + "_" + members]');
        for member = members
            step = block + "_step";
            addFunction(path + "/" + member + "/" + step, "p.dt" + extractAfter(rateGroup(scope), "g"), inputs, outputs, ...
                false, replace(script, "<member>", member));
            describe(path + "/" + member + "/" + step, [icons(block), "level: " + member, periods(rateGroup(scope))]);
            for q = 1:numel(inputs)
                add_line(path + "/" + member, inputs(q) + "/1", step + "/" + q, "autorouting", "smart");
            end
            for q = 1:size(outputs, 1)
                line = add_line(path + "/" + member, step + "/" + q, outputs(q, 1) + "/1", "autorouting", "smart");
                set_param(line, "Name", outputs(q, 1));   % the signal object belongs to the Variant Subsystem output (D78)
            end
        end
        readers(end + 1, :) = {scope, block, inputs};
        for q = 1:size(outputs, 1)
            produce(outputs(q, 1), scope, block + "/" + q, false, outputs(q, 2));
        end
    end

    function constant(scope, block, value, type, signal)
        if nargin < 5, signal = block; end
        add_block("simulink/Sources/Constant", scopePath(m, scope) + "/" + block, "Value", value, "OutDataTypeStr", type, ...
            "SampleTime", "inf");
        produce(signal, scope, block + "/1", true, type);
    end

    function digitalClock(scope, block, signal)
        add_block("simulink/Sources/Digital Clock", scopePath(m, scope) + "/" + block, "SampleTime", ...
            "p.dt" + extractAfter(rateGroup(scope), "g"));
        produce(signal, scope, block + "/1", false, "");
    end

    function unitDelay(scope, block, input, signal, type, initial)
        add_block("simulink/Discrete/Unit Delay", scopePath(m, scope) + "/" + block, "InitialCondition", initial, ...
            "SampleTime", "p.dt" + extractAfter(rateGroup(scope), "g"));
        readers(end + 1, :) = {scope, block, input};
        produce(signal, scope, block + "/1", false, type);
    end

    function produce(signal, scope, source, isConstant, type)
        assert(~isKey(m.signals, signal), "two blocks produce " + signal);
        m.signals(signal) = struct("scope", scope, "source", source, "constant", isConstant, "type", type);
    end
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
        add_block("simulink/Ports & Subsystems/" + direction + " Bus Element", path + "/" + block, "CreateNewPort", "on", ...
            "PortName", signal, "Element", "");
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

function addFunction(path, sampleTime, inputs, outputs, withIc, script)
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
    set_param(path, "Position", [0 0 380 max(60, 30 * ports)]);   % room for the port names (layout only)
    for k = 1:numel(inputs)   % "name:type" sets the type of an input
        parts = split(inputs(k), ":");
        if numel(parts) == 2
            d = chart.find("-isa", "Stateflow.Data", "Scope", "Input", "Name", char(parts(1)));
            d.DataType = char(parts(2));
        end
    end
end
