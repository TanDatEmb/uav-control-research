function [vehicle_attitude_setpoint, vel_sp, s] = positionControlStep(vehicle_local_position, trajectory_setpoint, ...
    takeoff_status, speed_up, vehicle_land_detected, s, sequence, gains, dt)
%POSITIONCONTROLSTEP Block mc_pos_control: ctrl.positionControl; vel_sp is its velocity setpoint, m/s NED.
%   The hover thrust estimate is NaN (none) with a flight sequence, else MPC_THR_HOVER.
    hover_thrust = NaN;
    if ~sequence
        hover_thrust = gains.MPC_THR_HOVER;
    end
    [vehicle_attitude_setpoint, position_sp, ~, s] = ctrl.positionControl(vehicle_local_position, trajectory_setpoint, ...
        takeoff_status.takeoff_state, speed_up, vehicle_land_detected.ground_contact, hover_thrust, s, gains, dt);
    vel_sp = [position_sp.vx; position_sp.vy; position_sp.vz];
end
