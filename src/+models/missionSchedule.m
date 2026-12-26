function rows = missionSchedule()
%MISSIONSCHEDULE models.firstFlightSchedule for a flight in segments (cfg.mission, issue #319).
%   rows = models.missionSchedule() puts mission_setpoint in the place of flight_sequencer, resets the velocity integrators
%   of mc_pos_control in an attitude segment and adds attitude_setpoint_select behind it. All other rows are the same.
%   Run by tools/run_loop.m; the model has these blocks when release/1.1 is in main.
    rows = models.firstFlightSchedule();
    at = find([rows.block] == "flight_sequencer");
    rows(at).block = "mission_setpoint";
    rows(at).outputs = ["trajectory_setpoint", "Bus: TrajectorySetpoint"; ...
        "mission_attitude_setpoint", "Bus: VehicleAttitudeSetpoint"; "offboard_control_mode", "Bus: OffboardControlMode"; ...
        "actuator_armed", "Bus: ActuatorArmed"; "sequence_taken_off", "boolean"; "sequence_disarmed", "boolean"];
    rows(at).call = "models.missionSetpointStep(vehicle_local_position, vehicle_land_detected_prev, s, k, p.dt3)";
    rows(at).state = "mission";
    rows(at).condition = "";
    rows(at).fallback = "";
    rows(at).icon = "Mission in segments";

    at = find([rows.block] == "mc_pos_control");
    rows(at).inputs = [rows(at).inputs, "offboard_control_mode"];
    rows(at).outputs(1, 1) = "position_attitude_setpoint";
    rows(at).call = "models.missionPositionControlStep(vehicle_local_position, trajectory_setpoint, takeoff_status, " + ...
        "speed_up_m_s, vehicle_land_detected_prev, offboard_control_mode, s, p, k)";
    rows(at).condition = "";
    rows(at).fallback = "";
    select = rows(at);
    select.block = "attitude_setpoint_select";
    select.inputs = ["offboard_control_mode", "position_attitude_setpoint", "mission_attitude_setpoint"];
    select.outputs = ["vehicle_attitude_setpoint", "Bus: VehicleAttitudeSetpoint"];
    select.call = "models.selectAttitudeSetpoint(offboard_control_mode, position_attitude_setpoint, mission_attitude_setpoint)";
    select.state = "";
    select.icon = "Position controller\nor mission";
    rows = [rows(1:at), select, rows(at + 1:end)];
end
