function [vehicle_attitude_setpoint, vel_sp, s] = positionControlStep(vehicle_local_position, trajectory_setpoint, ...
    takeoff_status, speed_up, vehicle_land_detected, s, p)
%POSITIONCONTROLSTEP Block mc_pos_control: ctrl.positionControl; vel_sp is its velocity setpoint, m/s NED.
    [vehicle_attitude_setpoint, position_sp, ~, s] = ctrl.positionControl(vehicle_local_position, trajectory_setpoint, ...
        takeoff_status.takeoff_state, speed_up, vehicle_land_detected.ground_contact, p.hover_thrust, s, p.pos, p.dt3);
    vel_sp = [position_sp.vx; position_sp.vy; position_sp.vz];
end
