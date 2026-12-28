function buses = icd_buses()
%ICD_BUSES Interface contract: single source of truth for all inter-module signals (ICD rev 2, ADR-0004).
%
%   buses = icd_buses() returns a struct of Simulink.Bus objects, one field per bus.
%
%   Naming (ADR-0004 D22 to D26): a bus object takes the PX4 v1.18.0 message type name (VehicleLocalPosition,
%   from the .msg file name); signals, ports and logs take the topic name (vehicle_local_position,
%   vehicle_local_position_groundtruth). A PX4-named bus carries a subset of that message's fields, in PX4 order
%   and with PX4 array sizes, never an extra field (D23). Extra data goes on a non-PX4 bus (PlantState).
%   PX4 float32 is double; timestamps are uint64 microseconds since simulation start (D24), converted to seconds
%   only through util.timeUsToS and util.timeSToUs. `timestamp` is the publish time, `timestamp_sample` the time
%   of the data. PX4 units are kept: normalised thrust, torque and motor values have the unit "1" with the range
%   in the description. PX4 reference: tag v1.18.0, commit 935addf1d6bec6e955b155494a52e7eb4b750eb3.
%
%   Conventions (ADR-0001, ADR-0004 D29): world NED, body FRD, quaternion [w x y z], Hamilton, FRD to NED.
%   The three groundtruth topics reuse the types VehicleLocalPosition, VehicleAttitude and VehicleAngularVelocity;
%   they are published by the plant at the base step (Ts_groundtruth in the description). The sensor buses
%   (ImuSample, GnssSample, BaroSample, MagSample) keep their names and `time_s` until sensors are built; their
%   periods are approved (ADR-0004 Q6, #117).
%
%   Every element MUST carry units and frame: this function errors if one is missing. Units are strings Simulink knows
%   (ADR-0004 D25): '' for a flag, count, bitfield or index, '1' for a dimensionless value, never '-' (Simulink R2025b
%   rejects it). So boolean, int8, uint8, uint16, uint32 and nested bus elements have no unit, all others have one. A frame that does not apply is '-'.
%   Additions come through an issue labelled `decision` plus an ADR update.

    E = @(name, dim, type, units, frame, desc) ...
        struct('name', name, 'dim', dim, 'type', type, ...
               'units', units, 'frame', frame, 'desc', desc);
    US = 'Publish time, microseconds since sim start';
    US_SAMPLE = 'Time of the data, microseconds since sim start';

    defs = struct('name', {}, 'ts', {}, 'tsGt', {}, 'desc', {}, 'elems', {});

    % PX4-named buses, in the order of the ICD doc, then the plant and sensor buses

    defs(end+1) = struct('name', 'VehicleLocalPosition', 'ts', 0.02, 'tsGt', 0.00025, ...
        'desc', 'Position, velocity and acceleration estimate (PX4 vehicle_local_position; groundtruth topic from the plant)', 'elems', [ ...
        E('timestamp', 1, 'uint64', 'us', '-', US),
        E('timestamp_sample', 1, 'uint64', 'us', '-', US_SAMPLE),
        E('xy_valid', 1, 'boolean', '', '-', 'Horizontal position valid'),
        E('z_valid', 1, 'boolean', '', '-', 'Vertical position valid'),
        E('v_xy_valid', 1, 'boolean', '', '-', 'Horizontal velocity valid'),
        E('v_z_valid', 1, 'boolean', '', '-', 'Vertical velocity valid'),
        E('x', 1, 'double', 'm', 'NED', 'North position relative to home'),
        E('y', 1, 'double', 'm', 'NED', 'East position relative to home'),
        E('z', 1, 'double', 'm', 'NED', 'Down position relative to home'),
        E('vx', 1, 'double', 'm/s', 'NED', 'North velocity'),
        E('vy', 1, 'double', 'm/s', 'NED', 'East velocity'),
        E('vz', 1, 'double', 'm/s', 'NED', 'Down velocity'),
        E('z_deriv', 1, 'double', 'm/s', 'NED', 'Vertical velocity of the position estimate (ideal: equals vz)'),
        E('ax', 1, 'double', 'm/s^2', 'NED', 'North acceleration (ideal: truth derivative)'),
        E('ay', 1, 'double', 'm/s^2', 'NED', 'East acceleration'),
        E('az', 1, 'double', 'm/s^2', 'NED', 'Down acceleration'),
        E('heading', 1, 'double', 'rad', 'NED', 'Euler yaw, -pi to pi'),
        E('dist_bottom_valid', 1, 'boolean', '', '-', 'Distance to ground valid (constant false: no range sensor)'),
        E('dist_bottom', 1, 'double', 'm', '-', 'Distance to ground (constant 0)'),
        E('dist_bottom_sensor_bitfield', 1, 'uint8', '', '-', 'Distance sensor bitset (constant 0)') ]);

    defs(end+1) = struct('name', 'VehicleAttitude', 'ts', 0.004, 'tsGt', 0.00025, ...
        'desc', 'Attitude estimate (PX4 vehicle_attitude; groundtruth topic from the plant)', 'elems', [ ...
        E('timestamp', 1, 'uint64', 'us', '-', US),
        E('timestamp_sample', 1, 'uint64', 'us', '-', US_SAMPLE),
        E('q', 4, 'double', '1', 'FRD to NED', 'Quaternion [w x y z], Hamilton, unit norm, rotates FRD to NED') ]);

    defs(end+1) = struct('name', 'VehicleAngularVelocity', 'ts', 0.002, 'tsGt', 0.00025, ...
        'desc', 'Angular velocity estimate (PX4 vehicle_angular_velocity; groundtruth topic from the plant)', 'elems', [ ...
        E('timestamp', 1, 'uint64', 'us', '-', US),
        E('timestamp_sample', 1, 'uint64', 'us', '-', US_SAMPLE),
        E('xyz', 3, 'double', 'rad/s', 'FRD', 'Angular velocity of the body w.r.t. inertial space'),
        E('xyz_derivative', 3, 'double', 'rad/s^2', 'FRD', 'Angular acceleration (estimate: IMU_DGYRO_CUTOFF low-pass, groundtruth: unfiltered)') ]);

    defs(end+1) = struct('name', 'VehicleAcceleration', 'ts', 0.002, 'tsGt', NaN, ...
        'desc', 'Specific force (PX4 vehicle_acceleration)', 'elems', [ ...
        E('timestamp', 1, 'uint64', 'us', '-', US),
        E('timestamp_sample', 1, 'uint64', 'us', '-', US_SAMPLE),
        E('xyz', 3, 'double', 'm/s^2', 'FRD', 'Specific force including gravity, (0, 0, -g) at rest (ideal: R^T (a - g))') ]);

    defs(end+1) = struct('name', 'TrajectorySetpoint', 'ts', 0.02, 'tsGt', NaN, ...
        'desc', 'Position and velocity setpoint from the scenario (PX4 trajectory_setpoint)', 'elems', [ ...
        E('timestamp', 1, 'uint64', 'us', '-', US),
        E('position', 3, 'double', 'm', 'NED', 'Position setpoint, NaN = not controlled'),
        E('velocity', 3, 'double', 'm/s', 'NED', 'Velocity setpoint, NaN = not controlled'),
        E('acceleration', 3, 'double', 'm/s^2', 'NED', 'Acceleration setpoint, NaN = not controlled'),
        E('yaw', 1, 'double', 'rad', 'NED', 'Yaw setpoint, -pi to pi'),
        E('yawspeed', 1, 'double', 'rad/s', 'NED', 'Yaw rate setpoint about NED z') ]);

    defs(end+1) = struct('name', 'VehicleAttitudeSetpoint', 'ts', 0.02, 'tsGt', NaN, ...
        'desc', 'Attitude and thrust setpoint from the position controller (PX4 vehicle_attitude_setpoint)', 'elems', [ ...
        E('timestamp', 1, 'uint64', 'us', '-', US),
        E('yaw_sp_move_rate', 1, 'double', 'rad/s', '-', 'Yaw setpoint move rate'),
        E('q_d', 4, 'double', '1', 'FRD to NED', 'Desired quaternion [w x y z], unit norm'),
        E('thrust_body', 3, 'double', '1', 'FRD', 'Normalised thrust, -1 to 1 (hover = [0 0 -MPC_THR_HOVER])') ]);

    defs(end+1) = struct('name', 'OffboardControlMode', 'ts', 0.02, 'tsGt', NaN, ...
        'desc', 'Which setpoints a mission sets (PX4 offboard_control_mode)', 'elems', [ ...
        E('timestamp', 1, 'uint64', 'us', '-', US),
        E('position', 1, 'boolean', '', '-', 'A position setpoint is set'),
        E('velocity', 1, 'boolean', '', '-', 'A velocity setpoint is set'),
        E('acceleration', 1, 'boolean', '', '-', 'An acceleration setpoint is set'),
        E('attitude', 1, 'boolean', '', '-', 'Attitude setpoint from the mission, position control off') ]);

    defs(end+1) = struct('name', 'VehicleRatesSetpoint', 'ts', 0.004, 'tsGt', NaN, ...
        'desc', 'Body-rate setpoint from the attitude controller (PX4 vehicle_rates_setpoint)', 'elems', [ ...
        E('timestamp', 1, 'uint64', 'us', '-', US),
        E('roll', 1, 'double', 'rad/s', 'FRD', 'Roll rate setpoint'),
        E('pitch', 1, 'double', 'rad/s', 'FRD', 'Pitch rate setpoint'),
        E('yaw', 1, 'double', 'rad/s', 'FRD', 'Yaw rate setpoint'),
        E('thrust_body', 3, 'double', '1', 'FRD', 'Normalised thrust, -1 to 1 (PX4 comment says NED; the frame is FRD)'),
        E('reset_integral', 1, 'boolean', '', '-', 'Reset the rate integrator') ]);

    defs(end+1) = struct('name', 'VehicleTorqueSetpoint', 'ts', 0.002, 'tsGt', NaN, ...
        'desc', 'Normalised torque setpoint from the rate controller (PX4 vehicle_torque_setpoint)', 'elems', [ ...
        E('timestamp', 1, 'uint64', 'us', '-', US),
        E('timestamp_sample', 1, 'uint64', 'us', '-', US_SAMPLE),
        E('xyz', 3, 'double', '1', 'FRD', 'Normalised torque, -1 to 1') ]);

    defs(end+1) = struct('name', 'VehicleThrustSetpoint', 'ts', 0.002, 'tsGt', NaN, ...
        'desc', 'Normalised thrust setpoint from the rate controller (PX4 vehicle_thrust_setpoint)', 'elems', [ ...
        E('timestamp', 1, 'uint64', 'us', '-', US),
        E('timestamp_sample', 1, 'uint64', 'us', '-', US_SAMPLE),
        E('xyz', 3, 'double', '1', 'FRD', 'Normalised thrust, -1 to 1, NaN stops the motors') ]);

    defs(end+1) = struct('name', 'ActuatorMotors', 'ts', 0.002, 'tsGt', NaN, ...
        'desc', 'Normalised motor thrust from the allocator (PX4 actuator_motors)', 'elems', [ ...
        E('timestamp', 1, 'uint64', 'us', '-', US),
        E('timestamp_sample', 1, 'uint64', 'us', '-', US_SAMPLE),
        E('reversible_flags', 1, 'uint16', '', '-', 'Bitset of reversible motors (always 0)'),
        E('control', 12, 'double', '1', 'motor index, ADR-0002 D18', 'Normalised thrust, 0 to 1 used, NaN = disarmed or unused slot') ]);

    defs(end+1) = struct('name', 'ActuatorOutputs', 'ts', 0.002, 'tsGt', NaN, ...
        'desc', 'Rotor speed commands of the output stage (PX4 actuator_outputs)', 'elems', [ ...
        E('timestamp', 1, 'uint64', 'us', '-', US),
        E('noutputs', 1, 'uint32', '', '-', 'Number of outputs'),
        E('output', 16, 'double', 'rad/s', 'rotor index', 'Rotor speed command: SIM_GZ_EC_MIN to SIM_GZ_EC_MAX armed, SIM_GZ_EC_DIS disarmed') ]);

    defs(end+1) = struct('name', 'ActuatorArmed', 'ts', 0.02, 'tsGt', NaN, ...
        'desc', 'Arming state from the scenario (PX4 actuator_armed)', 'elems', [ ...
        E('timestamp', 1, 'uint64', 'us', '-', US),
        E('armed', 1, 'boolean', '', '-', 'Armed'),
        E('lockdown', 1, 'boolean', '', '-', 'Lockdown'),
        E('kill', 1, 'boolean', '', '-', 'Kill switch') ]);

    defs(end+1) = struct('name', 'ControlAllocatorStatus', 'ts', 0.002, 'tsGt', NaN, ...
        'desc', 'Allocation result for the rate controller (PX4 control_allocator_status)', 'elems', [ ...
        E('timestamp', 1, 'uint64', 'us', '-', US),
        E('torque_setpoint_achieved', 1, 'boolean', '', '-', 'Torque setpoint achieved (unallocated norm squared below 1e-6)'),
        E('unallocated_torque', 3, 'double', '1', 'FRD', 'Torque setpoint minus allocated torque, normalised'),
        E('thrust_setpoint_achieved', 1, 'boolean', '', '-', 'Thrust setpoint achieved'),
        E('unallocated_thrust', 3, 'double', '1', 'FRD', 'Thrust setpoint minus allocated thrust, normalised') ]);

    defs(end+1) = struct('name', 'TakeoffStatus', 'ts', 0.02, 'tsGt', NaN, ...
        'desc', 'Takeoff state machine state (PX4 takeoff_status)', 'elems', [ ...
        E('timestamp', 1, 'uint64', 'us', '-', US),
        E('takeoff_state', 1, 'uint8', '', '-', 'TAKEOFF_STATE constant, 0 to 5') ]);

    defs(end+1) = struct('name', 'VehicleLandDetected', 'ts', 0.02, 'tsGt', NaN, ...
        'desc', 'Landing state (PX4 vehicle_land_detected)', 'elems', [ ...
        E('timestamp', 1, 'uint64', 'us', '-', US),
        E('ground_contact', 1, 'boolean', '', '-', 'Ground contact'),
        E('maybe_landed', 1, 'boolean', '', '-', 'Maybe landed'),
        E('landed', 1, 'boolean', '', '-', 'Landed'),
        E('has_low_throttle', 1, 'boolean', '', '-', 'Low throttle'),
        E('vertical_movement', 1, 'boolean', '', '-', 'Vertical movement'),
        E('horizontal_movement', 1, 'boolean', '', '-', 'Horizontal movement'),
        E('rotational_movement', 1, 'boolean', '', '-', 'Rotational movement') ]);

    defs(end+1) = struct('name', 'HoverThrustEstimate', 'ts', 0.02, 'tsGt', NaN, ...
        'desc', 'Hover thrust estimate (PX4 hover_thrust_estimate)', 'elems', [ ...
        E('timestamp', 1, 'uint64', 'us', '-', US),
        E('timestamp_sample', 1, 'uint64', 'us', '-', 'Time of the thrust setpoint last used'),
        E('hover_thrust', 1, 'double', '1', '-', 'Normalised hover thrust, 0.1 to 0.9, use only while valid'),
        E('hover_thrust_var', 1, 'double', '1', '-', 'Variance of the hover thrust'),
        E('accel_innov', 1, 'double', 'm/s^2', 'up', 'Innovation of the last acceleration fusion'),
        E('accel_innov_var', 1, 'double', 'm^2/s^4', 'up', 'Innovation variance of the last acceleration fusion'),
        E('accel_innov_test_ratio', 1, 'double', '1', '-', 'Normalised innovation squared over the gate, below 1 is accepted'),
        E('accel_noise_var', 1, 'double', 'm^2/s^4', 'up', 'Vertical acceleration noise variance from the residual'),
        E('valid', 1, 'boolean', '', '-', 'Estimate valid') ]);

    defs(end+1) = struct('name', 'PlantState', 'ts', 0.00025, 'tsGt', NaN, ...
        'desc', 'Plant internals for logger and metrics only, not a PX4 message (ADR-0004 D25)', 'elems', [ ...
        E('timestamp', 1, 'uint64', 'us', '-', US),
        E('rotor_speed_rad_s', 12, 'double', 'rad/s', 'rotor index', 'Rotor speeds, unused slots NaN (PX4 esc_status uses rpm, so not reused)'),
        E('rotor_thrust_n', 12, 'double', 'N', 'rotor index', 'Rotor thrusts, unused slots NaN'),
        E('force_body_n', 3, 'double', 'N', 'FRD', 'Total force on the body including contact'),
        E('torque_body_nm', 3, 'double', 'N*m', 'FRD', 'Total torque on the body including contact'),
        E('in_contact', 1, 'boolean', '', '-', 'Ground contact active (ADR-0003 contact model)') ]);

    defs(end+1) = struct('name', 'ActuatorSaturation', 'ts', 0.002, 'tsGt', NaN, ...
        'desc', 'Motor commands at a limit, not a PX4 message; the field is that of PX4 control_allocator_status (ADR-0004, #318)', 'elems', [ ...
        E('timestamp', 1, 'uint64', 'us', '-', US),
        E('actuator_saturation', 16, 'int8', '', 'rotor index', '2 at the maximum, -2 at the minimum, 0 neither, unused slots 0') ]);

    % Rotor-group interface buses (ADR-0005 D35): not PX4 messages, 12 rotor slots of which CA_ROTOR_COUNT are used;
    % unused slots are NaN in numeric fields and false in propeller_model_valid. No timestamp field (D35).

    defs(end+1) = struct('name', 'MassProperties', 'ts', 0.00025, 'tsGt', NaN, ...
        'desc', 'Mass properties of the vehicle, input of the rigid body (ADR-0005 D32, D35)', 'elems', [ ...
        E('mass_kg', 1, 'double', 'kg', '-', 'Total mass (L0: SDF 2.0643)'),
        E('inertia_kg_m2', [3 3], 'double', 'kg*m^2', 'FRD about CG', 'Inertia tensor about the centre of mass (L0: SDF diagonal)'),
        E('cg_frd_m', 3, 'double', 'm', 'FRD from body origin', 'Centre of mass position from the body origin base_link (L0: 0)') ]);

    defs(end+1) = struct('name', 'RotorEnvironment', 'ts', 0.00025, 'tsGt', NaN, ...
        'desc', 'Air and body motion seen by the rotors, built by plant.rotorEnvironment from the start-of-step state (ADR-0005 D35)', 'elems', [ ...
        E('air_density_kg_m3', 1, 'double', 'kg/m^3', '-', 'Air density (L0: 1.225)'),
        E('air_velocity_frd_m_s', 3, 'double', 'm/s', 'FRD, body minus wind, at origin', 'Body velocity relative to the air at the body origin'),
        E('body_rates_frd_rad_s', 3, 'double', 'rad/s', 'FRD', 'Angular velocity of the body w.r.t. inertial space'),
        E('height_agl_m', 1, 'double', 'm', 'origin above ground', 'Height of the body origin above ground, ground_z_ned_m - z'),
        E('down_axis_frd', 3, 'double', '1', 'NED down in FRD', 'Unit vector of NED down expressed in FRD') ]);

    defs(end+1) = struct('name', 'PowerBus', 'ts', 0.00025, 'tsGt', NaN, ...
        'desc', 'Electrical bus seen by the ESCs (ADR-0005 D35)', 'elems', [ ...
        E('bus_voltage_v', 1, 'double', 'V', '-', 'Bus voltage at the ESCs (L0: 14.8)') ]);

    defs(end+1) = struct('name', 'RotorWrench', 'ts', 0.00025, 'tsGt', NaN, ...
        'desc', 'Force and moment of each rotor on the body, column i acts at hub i (ADR-0005 D34, D35)', 'elems', [ ...
        E('force_frd_n', [3 12], 'double', 'N', 'FRD at hub i', 'Rotor force, column per rotor, unused columns NaN (L0: [0 0 -T_i])'),
        E('moment_frd_nm', [3 12], 'double', 'N*m', 'FRD', 'Rotor moment (reaction, rolling, gyroscopic), column per rotor, unused columns NaN (L0: [0 0 s_i k_m T_i])') ]);

    defs(end+1) = struct('name', 'RotorTelemetry', 'ts', 0.00025, 'tsGt', NaN, ...
        'desc', 'Per-rotor internals at the rotor block output (ADR-0005 D35)', 'elems', [ ...
        E('rotor_speed_rad_s', 12, 'double', 'rad/s', 'rotor index', 'Rotor speeds, unused slots NaN'),
        E('rotor_thrust_n', 12, 'double', 'N', 'rotor index', 'Rotor thrusts, unused slots NaN'),
        E('motor_current_a', 12, 'double', 'A', 'rotor index', 'Motor winding currents, unused slots NaN (L0: 0)'),
        E('battery_current_a', 12, 'double', 'A', 'rotor index', 'Battery-side ESC currents, discharge positive, unused slots NaN (L0: 0)'),
        E('esc_duty', 12, 'double', '1', 'rotor index', 'ESC duty, 0 to 1, unused slots NaN (L0: 0)'),
        E('winding_temperature_degc', 12, 'double', 'degC', 'rotor index', 'Motor winding temperature, unused slots NaN (L0: 25)'),
        E('propeller_model_valid', 12, 'boolean', '', 'rotor index', 'Propeller model inside its valid range, unused slots false (L0: true)') ]);

    defs(end+1) = struct('name', 'ExternalWrench', 'ts', 0.00025, 'tsGt', NaN, ...
        'desc', 'External force and torque on the body at the origin; also the type of the body-aero input of plant.wrenchSum (ADR-0005 D35)', 'elems', [ ...
        E('force_frd_n', 3, 'double', 'N', 'FRD at origin', 'External force (L0: 0, scenario impulse)'),
        E('torque_frd_nm', 3, 'double', 'N*m', 'FRD at origin', 'External torque about the origin (L0: 0)') ]);

    defs(end+1) = struct('name', 'ImuSample', 'ts', 0.001, 'tsGt', NaN, ...
        'desc', 'Simulated IMU output as seen by the autopilot', 'elems', [ ...
        E('time_s',       1, 'double',  's',     '-',   'Measurement time since sim start'), ...
        E('gyro_rad_s',   3, 'double',  'rad/s', 'FRD', 'Angular rate of body w.r.t. inertial'), ...
        E('accel_m_s2',   3, 'double',  'm/s^2', 'FRD', 'Specific force (hover = [0 0 -g])'), ...
        E('valid',        1, 'boolean', '',     '-',   'Sample valid') ]);

    defs(end+1) = struct('name', 'GnssSample', 'ts', 0.1, 'tsGt', NaN, ...
        'desc', 'Simulated GNSS output', 'elems', [ ...
        E('time_s',       1, 'double',  's',     '-',   'Measurement time since sim start'), ...
        E('pos_ned_m',    3, 'double',  'm',     'NED', 'Position relative to home'), ...
        E('vel_ned_m_s',  3, 'double',  'm/s',   'NED', 'Velocity'), ...
        E('fix_valid',    1, 'boolean', '',     '-',   'Fix available') ]);

    defs(end+1) = struct('name', 'BaroSample', 'ts', 0.02, 'tsGt', NaN, ...
        'desc', 'Simulated barometer output', 'elems', [ ...
        E('time_s',       1, 'double',  's',     '-',   'Measurement time since sim start'), ...
        E('pressure_pa',  1, 'double',  'Pa',    '-',   'Static pressure (raw, no altitude sign ambiguity)'), ...
        E('valid',        1, 'boolean', '',     '-',   'Sample valid') ]);

    defs(end+1) = struct('name', 'MagSample', 'ts', 0.02, 'tsGt', NaN, ...
        'desc', 'Simulated magnetometer output', 'elems', [ ...
        E('time_s',       1, 'double',  's',     '-',   'Measurement time since sim start'), ...
        E('field_T',      3, 'double',  'T',     'FRD', 'Magnetic flux density'), ...
        E('valid',        1, 'boolean', '',     '-',   'Sample valid') ]);

    defs(end+1) = struct('name', 'BatteryStatus', 'ts', 0.1, 'tsGt', NaN, ...
        'desc', 'Battery telemetry visible to the autopilot, one pack, always valid (PX4 battery_status)', 'elems', [ ...
        E('timestamp', 1, 'uint64', 'us', '-', US),
        E('voltage_v', 1, 'double', 'V', '-', 'Pack terminal voltage'),
        E('current_a', 1, 'double', 'A', '-', 'Pack current, discharge positive'),
        E('remaining', 1, 'double', '1', '-', 'Remaining capacity fraction, 0 to 1') ]);

    defs(end+1) = struct('name', 'EscReport', 'ts', 0.02, 'tsGt', NaN, ...
        'desc', 'Telemetry of one ESC, element of EscStatus.esc (PX4 message EscReport)', 'elems', [ ...
        E('timestamp', 1, 'uint64', 'us', '-', US),
        E('esc_rpm', 1, 'int32', 'rpm', '-', 'Motor speed, rounded; positive in the normal direction of each motor'),
        E('esc_voltage', 1, 'double', 'V', '-', 'Voltage at the ESC'),
        E('esc_current', 1, 'double', 'A', '-', 'Battery-side current, negative when braking (motor L0: 0)'),
        E('esc_temperature', 1, 'double', 'degC', '-', 'ESC temperature, NaN = unknown (not modelled)'),
        E('motor_temperature', 1, 'int16', 'degC', '-', 'Motor winding temperature, rounded (constant until modelled)'),
        E('failures', 1, 'uint16', '', '-', 'FAILURE bitset (constant 0: no ESC fault is modelled)') ]);

    defs(end+1) = struct('name', 'EscStatus', 'ts', 0.02, 'tsGt', NaN, ...
        'desc', 'ESC telemetry visible to the autopilot (PX4 esc_status), default period, see config/vehicle/esc_status_params.m', 'elems', [ ...
        E('timestamp', 1, 'uint64', 'us', '-', US),
        E('counter', 1, 'uint16', '', '-', 'Number of publications, wraps to 0'),
        E('esc_count', 1, 'uint8', '', '-', 'Number of connected ESCs'),
        E('esc_connectiontype', 1, 'uint8', '', '-', 'ESC_CONNECTION_TYPE constant, 4 = CAN'),
        E('esc_online_flags', 1, 'uint16', '', 'motor index', 'Bitset of ESCs that report'),
        E('esc_armed_flags', 1, 'uint16', '', 'motor index', 'Bitset of armed ESCs (DroneCAN: every ESC, also when disarmed)'),
        E('esc', 12, 'Bus: EscReport', '', 'motor index', 'Report of each ESC, unused slots 0') ]);

    buses = struct();
    for i = 1:numel(defs)
        d = defs(i);
        cellElems = cell(1, numel(d.elems));
        for k = 1:numel(d.elems)
            e = d.elems(k);
            % Enforced here, on the raw definition (a check on the built Description would be vacuous).
            noUnit = strlength(string(e.units)) == 0;
            unitless = ismember(string(e.type), ["boolean", "int8", "uint8", "uint16", "uint32"]) ...   % flag, count, bitfield, index, state
                || startsWith(string(e.type), "Bus: ");   % a nested bus: its own elements have the units
            if noUnit ~= unitless || string(e.units) == "-" || strlength(string(e.frame)) == 0
                error('icd_buses:incomplete', ...
                    ['Element %s.%s needs units and frame (units: '''' exactly for a flag, count, bitfield, index or nested bus, ' ...
                    '''1'' for a dimensionless value; frame: ''-'' only when truly not applicable).'], ...
                    d.name, e.name);
            end
            be = Simulink.BusElement;
            be.Name        = e.name;
            be.Dimensions  = e.dim;
            be.DataType    = e.type;
            be.DocUnits    = e.units;
            be.Description = sprintf('%s | %s', e.frame, e.desc);
            cellElems{k} = be;
        end
        b = Simulink.Bus;
        b.Elements    = [cellElems{:}];
        if isnan(d.tsGt)
            b.Description = sprintf('%s [Ts=%g s]', d.desc, d.ts);
        else
            b.Description = sprintf('%s [Ts=%g s; Ts_groundtruth=%g s]', d.desc, d.ts, d.tsGt);
        end
        buses.(d.name) = b;
    end
end
