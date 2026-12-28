function [hover_thrust_estimate, s] = hoverThrustEstimatorStep(vehicle_local_position, vehicle_attitude, thrust_sp, ...
    unallocated_thrust, vehicle_land_detected, actuator_armed, s, gains, p_hover_thrust, dt1)
%HOVERTHRUSTESTIMATORSTEP Block hover_thrust_estimator: ctrl.hoverThrustEstimator on the thrust of the latest G1 tick, dt1 earlier.
    step = uint64(round(dt1 * 1e6));
    time = max(vehicle_local_position.timestamp, step) - step;   % 0 at the first tick
    thrust = struct("timestamp", time, "timestamp_sample", time, "xyz", thrust_sp);
    if isnan(s.hover)   % first tick
        first = ctrl.hoverThrustEstimatorInit(gains, p_hover_thrust, false);
        s.hover = first.hover;
    end
    [hover_thrust_estimate, s] = ctrl.hoverThrustEstimator(vehicle_local_position, vehicle_attitude, thrust, unallocated_thrust, ...
        vehicle_land_detected.landed, actuator_armed.armed, s, gains, p_hover_thrust);
end
