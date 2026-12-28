function [vehicle_land_detected, s] = landDetectorStep(vehicle_local_position, vehicle_angular_velocity, ...
    vehicle_acceleration, thrust_sp, trajectory_setpoint, armed, hover_thrust_estimate, s, gains)
%LANDDETECTORSTEP Block land_detector: ctrl.landDetector. thrust_sp is the thrust of the latest G1 tick before this one.
%   Only with a flight sequence. The hover thrust goes in when a valid estimate of this tick is there, else NaN (PX4 takes
%   the time of the last valid publication: an estimator that stopped publishing leaves its old message behind).
    timestamp = vehicle_local_position.timestamp;
    thrust = struct("timestamp", timestamp, "timestamp_sample", timestamp, "xyz", thrust_sp);
    hover_thrust = NaN;
    if hover_thrust_estimate.valid && hover_thrust_estimate.timestamp == timestamp
        hover_thrust = hover_thrust_estimate.hover_thrust;
    end
    [vehicle_land_detected, s] = ctrl.landDetector(vehicle_local_position, vehicle_angular_velocity, vehicle_acceleration, ...
        thrust, trajectory_setpoint, armed, hover_thrust, s, gains);
end
