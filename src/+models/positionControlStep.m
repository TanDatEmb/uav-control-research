function [vehicle_attitude_setpoint, vel_sp, s] = positionControlStep(vehicle_local_position, trajectory_setpoint, ...
    mission_attitude_setpoint, takeoff_status, speed_up, offboard_control_mode, hover_thrust_estimate, vehicle_land_detected, s, gains, dt)
%POSITIONCONTROLSTEP Block mc_pos_control: ctrl.positionControl; vel_sp is its velocity setpoint, m/s NED.
%   The hover thrust estimate is used while it is valid; without one the last value stays, MPC_THR_HOVER at first.
%   In an attitude segment of a mission (offboard_control_mode.attitude) the attitude setpoint of the mission passes through,
%   vel_sp is 0 and the velocity integrators are zero after every tick, as PX4 v1.18.0 MulticopterPositionControl::Run keeps
%   them while position control is off (resetIntegral). The velocity derivative filter goes on, as in PX4.
    hover_thrust = NaN;
    if hover_thrust_estimate.valid
        hover_thrust = hover_thrust_estimate.hover_thrust;
    end
    [vehicle_attitude_setpoint, position_sp, ~, s] = ctrl.positionControl(vehicle_local_position, trajectory_setpoint, ...
        takeoff_status.takeoff_state, speed_up, vehicle_land_detected.ground_contact, hover_thrust, s, gains, dt);
    vel_sp = [position_sp.vx; position_sp.vy; position_sp.vz];
    if offboard_control_mode.attitude
        vehicle_attitude_setpoint = mission_attitude_setpoint;
        vel_sp = zeros(3, 1);
        s.vel_int = zeros(3, 1);
    end
end
