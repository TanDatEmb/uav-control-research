function [vehicle_land_detected, s] = landDetectorStep(vehicle_local_position, vehicle_angular_velocity, ...
    vehicle_acceleration, thrust_sp, trajectory_setpoint, armed, s, p)
%LANDDETECTORSTEP Block land_detector: ctrl.landDetector. thrust_sp is the thrust of the latest G1 tick before this one.
    timestamp = vehicle_local_position.timestamp;
    thrust = struct("timestamp", timestamp, "timestamp_sample", timestamp, "xyz", thrust_sp);
    [vehicle_land_detected, s] = ctrl.landDetector(vehicle_local_position, vehicle_angular_velocity, vehicle_acceleration, ...
        thrust, trajectory_setpoint, armed, p.hover_thrust, s, p.pos);
end
