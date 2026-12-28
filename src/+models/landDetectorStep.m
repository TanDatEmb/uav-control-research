function [vehicle_land_detected, s] = landDetectorStep(vehicle_local_position, vehicle_angular_velocity, ...
    vehicle_acceleration, thrust_sp, trajectory_setpoint, armed, hover_thrust_estimate, s, gains)
%LANDDETECTORSTEP Block land_detector: ctrl.landDetector. thrust_sp is the thrust of the latest G1 tick before this one.
%   Only with a flight sequence. The hover thrust estimate goes in while it is valid, else NaN.
    timestamp = vehicle_local_position.timestamp;
    thrust = struct("timestamp", timestamp, "timestamp_sample", timestamp, "xyz", thrust_sp);
    hover_thrust = NaN;
    if hover_thrust_estimate.valid
        hover_thrust = hover_thrust_estimate.hover_thrust;
    end
    [vehicle_land_detected, s] = ctrl.landDetector(vehicle_local_position, vehicle_angular_velocity, vehicle_acceleration, ...
        thrust, trajectory_setpoint, armed, hover_thrust, s, gains);
end
