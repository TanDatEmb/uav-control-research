function [trajectory_setpoint, mission_attitude_setpoint, actuator_armed, taken_off, disarmed, offboard_control_mode, s] = ...
    flightSequencerStep(vehicle_local_position, vehicle_land_detected, s, k, dt)
%FLIGHTSEQUENCERSTEP Block flight_sequencer: the setpoints and the arming of the flight, and two state flags that are logged.
%   With k.mission (cfg.mission of tools/run_loop.m, #319) a flight in segments, ctrl.missionSetpoint, else ctrl.flightSequencer
%   with k.flight_sequence; s is the state of the one that runs. k has one of the two fields, so generated code has one branch.
    if isfield(k, "mission")
        [trajectory_setpoint, mission_attitude_setpoint, offboard_control_mode, actuator_armed, s] = ctrl.missionSetpoint( ...
            vehicle_local_position, vehicle_land_detected, s, k.gains, k.mission, dt);
    else
        [trajectory_setpoint, actuator_armed, s] = ctrl.flightSequencer(vehicle_local_position, vehicle_land_detected, s, ...
            k.gains, k.flight_sequence);
        [mission_attitude_setpoint, offboard_control_mode] = models.noAttitudeSegment(trajectory_setpoint);
    end
    taken_off = s.taken_off;
    disarmed = s.disarm.state;
end
