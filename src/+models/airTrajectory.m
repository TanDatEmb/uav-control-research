function [trajectory_setpoint, mission_attitude_setpoint, actuator_armed, taken_off, disarmed, offboard_control_mode] = ...
    airTrajectory(timestamp, air)
%AIRTRAJECTORY Setpoints of a start in the air, in place of ctrl.flightSequencer (issue #99).
%   models.airTrajectory(timestamp, air) returns the TrajectorySetpoint of the
%   position timeline air (k.air of models.loopSetup) at timestamp (uint64 us) and an ActuatorArmed that is always armed.
%   taken_off and disarmed are the logged flags of the flight sequence, always false here;
%   mission_attitude_setpoint and offboard_control_mode are those of models.noAttitudeSegment.
%   As tools/run_loop.m without a flight sequence: the column of the last time <= t, velocity and acceleration unset.
    column = sum(air.position_sp_times_s <= util.timeUsToS(timestamp) + 1e-12);   % the first time is 0
    trajectory_setpoint = struct("timestamp", timestamp, "position", air.position_sp(:, column), "velocity", NaN(3, 1), ...
        "acceleration", NaN(3, 1), "yaw", air.yaw_sp, "yawspeed", NaN);
    actuator_armed = struct("timestamp", timestamp, "armed", true, "lockdown", false, "kill", false);
    taken_off = false;
    disarmed = false;
    [mission_attitude_setpoint, offboard_control_mode] = models.noAttitudeSegment(trajectory_setpoint);
end
