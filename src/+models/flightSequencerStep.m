function [trajectory_setpoint, mission_attitude_setpoint, actuator_armed, taken_off, disarmed, offboard_control_mode, s] = ...
    flightSequencerStep(vehicle_local_position, vehicle_land_detected, s, gains, sequence, dt)
%FLIGHTSEQUENCERSTEP Block flight_sequencer: the setpoints and the arming of the flight, and two state flags that are logged.
%   sequence = k.flight_sequence. For cfg.mission (tools/run_loop.m, #319) it is the table of ctrl.missionTable, which has the
%   field start_s: ctrl.missionSetpoint flies its segments. Else it is the scenario of ctrl.flightSequencer. s is the state of
%   the one that runs; the field is known at compile time, so generated code has one branch.
    if isfield(sequence, "start_s")
        [trajectory_setpoint, mission_attitude_setpoint, offboard_control_mode, actuator_armed, s] = ctrl.missionSetpoint( ...
            vehicle_local_position, vehicle_land_detected, s, gains, sequence, dt);
    else
        [trajectory_setpoint, actuator_armed, s] = ctrl.flightSequencer(vehicle_local_position, vehicle_land_detected, s, ...
            gains, sequence);
        [mission_attitude_setpoint, offboard_control_mode] = models.noAttitudeSegment(trajectory_setpoint);
    end
    taken_off = s.taken_off;
    disarmed = s.disarm.state;
end
