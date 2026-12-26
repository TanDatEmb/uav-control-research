function [trajectory_setpoint, actuator_armed, taken_off, disarmed, s] = flightSequencerStep(vehicle_local_position, ...
    vehicle_land_detected, s, gains, flight_sequence)
%FLIGHTSEQUENCERSTEP Block flight_sequencer: ctrl.flightSequencer and the two state flags that are logged.
    [trajectory_setpoint, actuator_armed, s] = ctrl.flightSequencer(vehicle_local_position, vehicle_land_detected, s, ...
        gains, flight_sequence);
    taken_off = s.taken_off;
    disarmed = s.disarm.state;
end
