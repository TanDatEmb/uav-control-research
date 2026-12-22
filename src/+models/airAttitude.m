function [vehicle_attitude_setpoint, vel_sp] = airAttitude(timestamp, air)
%AIRATTITUDE Attitude setpoint of a start in the air with the position loop open (issue #99).
%   vehicle_attitude_setpoint = models.airAttitude(timestamp, air) returns the VehicleAttitudeSetpoint of the attitude
%   timeline air (p.air of models.loopSetup) at timestamp (uint64 us): the column of the last time <= t, constant thrust
%   and yaw rate feed-forward, as tools/run_loop.m. vel_sp is zero (no position control).
    column = sum(air.attitude_sp_times_s <= util.timeUsToS(timestamp) + 1e-12);   % the first time is 0
    vehicle_attitude_setpoint = struct("timestamp", timestamp, "yaw_sp_move_rate", air.yawspeed_ff_rad_s, ...
        "q_d", air.attitude_sp_q(:, column), "thrust_body", air.thrust_sp);
    vel_sp = zeros(3, 1);
end
