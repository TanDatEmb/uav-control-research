function [trajectory_setpoint, mission_attitude_setpoint, offboard_control_mode, actuator_armed, taken_off, disarmed, s] = ...
    missionSetpointStep(vehicle_local_position, vehicle_land_detected, s, k, dt)
%MISSIONSETPOINTSTEP Block mission_setpoint: ctrl.missionSetpoint and the two state flags that are logged.
    [trajectory_setpoint, mission_attitude_setpoint, offboard_control_mode, actuator_armed, s] = ctrl.missionSetpoint( ...
        vehicle_local_position, vehicle_land_detected, s, k.gains, k.mission, dt);
    taken_off = s.taken_off;
    disarmed = s.disarm.state;
end
