function expected = expectedBuses()
%EXPECTEDBUSES The 16 bus types of ICD rev 2 (first-flight-icd-rev2.md, section "ICD per bus"), typed from the doc,
%   plus the six rotor-group buses of ADR-0005 D35 and BatteryStatus (ADR-0004, Owner decision 2026-12-22, #117)
%   and ActuatorSaturation (#318).
%   One struct field per bus object (PX4 message type, plus PlantState, ActuatorSaturation and the D35 buses). Each entry is a Nx4 cell
%   {element name, Simulink data type, dimension, unit}, in the order of the doc, which is PX4 field order for
%   the PX4 types. PX4 float32 is double (ADR-0004 D24); timestamps are uint64 in us; normalised values carry
%   the unit "1" with the range in the description.
    u = "us"; one = "1"; none = "";
    expected.VehicleLocalPosition = {
        "timestamp", "uint64", 1, u; "timestamp_sample", "uint64", 1, u
        "xy_valid", "boolean", 1, none; "z_valid", "boolean", 1, none; "v_xy_valid", "boolean", 1, none; "v_z_valid", "boolean", 1, none
        "x", "double", 1, "m"; "y", "double", 1, "m"; "z", "double", 1, "m"
        "vx", "double", 1, "m/s"; "vy", "double", 1, "m/s"; "vz", "double", 1, "m/s"; "z_deriv", "double", 1, "m/s"
        "ax", "double", 1, "m/s^2"; "ay", "double", 1, "m/s^2"; "az", "double", 1, "m/s^2"
        "heading", "double", 1, "rad"
        "dist_bottom_valid", "boolean", 1, none; "dist_bottom", "double", 1, "m"; "dist_bottom_sensor_bitfield", "uint8", 1, none};
    expected.VehicleAttitude = {
        "timestamp", "uint64", 1, u; "timestamp_sample", "uint64", 1, u; "q", "double", 4, one};
    expected.VehicleAngularVelocity = {
        "timestamp", "uint64", 1, u; "timestamp_sample", "uint64", 1, u
        "xyz", "double", 3, "rad/s"; "xyz_derivative", "double", 3, "rad/s^2"};
    expected.VehicleAcceleration = {
        "timestamp", "uint64", 1, u; "timestamp_sample", "uint64", 1, u; "xyz", "double", 3, "m/s^2"};
    expected.TrajectorySetpoint = {
        "timestamp", "uint64", 1, u; "position", "double", 3, "m"; "velocity", "double", 3, "m/s"
        "acceleration", "double", 3, "m/s^2"; "yaw", "double", 1, "rad"; "yawspeed", "double", 1, "rad/s"};
    expected.VehicleAttitudeSetpoint = {
        "timestamp", "uint64", 1, u; "yaw_sp_move_rate", "double", 1, "rad/s"; "q_d", "double", 4, one
        "thrust_body", "double", 3, one};
    expected.OffboardControlMode = {
        "timestamp", "uint64", 1, u; "position", "boolean", 1, none; "velocity", "boolean", 1, none
        "acceleration", "boolean", 1, none; "attitude", "boolean", 1, none};
    expected.VehicleRatesSetpoint = {
        "timestamp", "uint64", 1, u; "roll", "double", 1, "rad/s"; "pitch", "double", 1, "rad/s"; "yaw", "double", 1, "rad/s"
        "thrust_body", "double", 3, one; "reset_integral", "boolean", 1, none};
    expected.VehicleTorqueSetpoint = {
        "timestamp", "uint64", 1, u; "timestamp_sample", "uint64", 1, u; "xyz", "double", 3, one};
    expected.VehicleThrustSetpoint = {
        "timestamp", "uint64", 1, u; "timestamp_sample", "uint64", 1, u; "xyz", "double", 3, one};
    expected.ActuatorMotors = {
        "timestamp", "uint64", 1, u; "timestamp_sample", "uint64", 1, u; "reversible_flags", "uint16", 1, none
        "control", "double", 12, one};
    expected.ActuatorOutputs = {
        "timestamp", "uint64", 1, u; "noutputs", "uint32", 1, none; "output", "double", 16, "rad/s"};
    expected.ActuatorArmed = {
        "timestamp", "uint64", 1, u; "armed", "boolean", 1, none; "lockdown", "boolean", 1, none; "kill", "boolean", 1, none};
    expected.ControlAllocatorStatus = {
        "timestamp", "uint64", 1, u; "torque_setpoint_achieved", "boolean", 1, none; "unallocated_torque", "double", 3, one
        "thrust_setpoint_achieved", "boolean", 1, none; "unallocated_thrust", "double", 3, one};
    expected.TakeoffStatus = {"timestamp", "uint64", 1, u; "takeoff_state", "uint8", 1, none};
    expected.VehicleLandDetected = {
        "timestamp", "uint64", 1, u
        "ground_contact", "boolean", 1, none; "maybe_landed", "boolean", 1, none; "landed", "boolean", 1, none
        "has_low_throttle", "boolean", 1, none; "vertical_movement", "boolean", 1, none
        "horizontal_movement", "boolean", 1, none; "rotational_movement", "boolean", 1, none};
    expected.HoverThrustEstimate = {   % issue #58
        "timestamp", "uint64", 1, u; "timestamp_sample", "uint64", 1, u; "hover_thrust", "double", 1, one
        "hover_thrust_var", "double", 1, one; "accel_innov", "double", 1, "m/s^2"; "accel_innov_var", "double", 1, "m^2/s^4"
        "accel_innov_test_ratio", "double", 1, one; "accel_noise_var", "double", 1, "m^2/s^4"; "valid", "boolean", 1, none};
    expected.PlantState = {
        "timestamp", "uint64", 1, u; "rotor_speed_rad_s", "double", 12, "rad/s"; "rotor_thrust_n", "double", 12, "N"
        "force_body_n", "double", 3, "N"; "torque_body_nm", "double", 3, "N*m"; "in_contact", "boolean", 1, none};
    expected.BatteryStatus = {
        "timestamp", "uint64", 1, u; "voltage_v", "double", 1, "V"; "current_a", "double", 1, "A"; "remaining", "double", 1, one};
    expected.ActuatorSaturation = {"timestamp", "uint64", 1, u; "actuator_saturation", "int8", 16, none};   % ADR-0004 (#318)
    % ESC telemetry (#343, ADR-0004 "ESC telemetry"), typed from the issue.
    expected.EscReport = {
        "timestamp", "uint64", 1, u; "esc_rpm", "int32", 1, "rpm"; "esc_voltage", "double", 1, "V"; "esc_current", "double", 1, "A"
        "esc_temperature", "double", 1, "degC"; "motor_temperature", "int16", 1, "degC"; "failures", "uint16", 1, none};
    expected.EscStatus = {
        "timestamp", "uint64", 1, u; "counter", "uint16", 1, none; "esc_count", "uint8", 1, none
        "esc_connectiontype", "uint8", 1, none; "esc_online_flags", "uint16", 1, none; "esc_armed_flags", "uint16", 1, none
        "esc", "Bus: EscReport", 12, none};
    % Rotor-group interface buses (ADR-0005 D35, issue #84), typed from the D35 table.
    expected.MassProperties = {
        "mass_kg", "double", 1, "kg"; "inertia_kg_m2", "double", [3 3], "kg*m^2"; "cg_frd_m", "double", 3, "m"};
    expected.RotorEnvironment = {
        "air_density_kg_m3", "double", 1, "kg/m^3"; "air_velocity_frd_m_s", "double", 3, "m/s"
        "body_rates_frd_rad_s", "double", 3, "rad/s"; "height_agl_m", "double", 1, "m"; "down_axis_frd", "double", 3, one};
    expected.PowerBus = {"bus_voltage_v", "double", 1, "V"};
    expected.RotorWrench = {
        "force_frd_n", "double", [3 12], "N"; "moment_frd_nm", "double", [3 12], "N*m"};
    expected.RotorTelemetry = {
        "rotor_speed_rad_s", "double", 12, "rad/s"; "rotor_thrust_n", "double", 12, "N"
        "motor_current_a", "double", 12, "A"; "battery_current_a", "double", 12, "A"; "esc_duty", "double", 12, one
        "winding_temperature_degc", "double", 12, "degC"; "propeller_model_valid", "boolean", 12, none};
    expected.ExternalWrench = {
        "force_frd_n", "double", 3, "N"; "torque_frd_nm", "double", 3, "N*m"};
end
