function [vehicle_attitude_setpoint, vel_sp, s] = missionPositionControlStep(vehicle_local_position, trajectory_setpoint, ...
    takeoff_status, speed_up, vehicle_land_detected, offboard_control_mode, s, p, k)
%MISSIONPOSITIONCONTROLSTEP Block mc_pos_control of a mission: models.positionControlStep, with the velocity integrators at
%   zero after every tick of an attitude segment, as PX4 v1.18.0 MulticopterPositionControl::Run does while position control
%   is off (resetIntegral). The outputs of such a tick are not used; the velocity derivative filter goes on, as in PX4.
    [vehicle_attitude_setpoint, vel_sp, s] = models.positionControlStep(vehicle_local_position, trajectory_setpoint, ...
        takeoff_status, speed_up, vehicle_land_detected, s, p, k);
    if offboard_control_mode.attitude
        s.vel_int = zeros(3, 1);
        vel_sp = zeros(3, 1);
    end
end
