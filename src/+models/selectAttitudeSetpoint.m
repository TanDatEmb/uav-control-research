function vehicle_attitude_setpoint = selectAttitudeSetpoint(offboard_control_mode, position_attitude_setpoint, mission_attitude_setpoint)
%SELECTATTITUDESETPOINT Attitude setpoint of the mission in an attitude segment, else the one of the position controller.
    vehicle_attitude_setpoint = position_attitude_setpoint;
    if offboard_control_mode.attitude
        vehicle_attitude_setpoint = mission_attitude_setpoint;
    end
end
