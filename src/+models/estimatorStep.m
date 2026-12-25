function [vehicle_local_position, vehicle_acceleration, vehicle_attitude, vehicle_angular_velocity, s] = estimatorStep(gt, s, ...
    gyro_filter_on, gravity_m_s2, gains, dt)
%ESTIMATORSTEP Block estimator: estimator.truthToEstimate with one output per topic. gt: struct of the truth topics.
    [est, s] = estimator.truthToEstimate(gt, s, models.estimatorParams(gyro_filter_on, gravity_m_s2, gains), dt);
    vehicle_local_position = est.vehicle_local_position;
    vehicle_attitude = est.vehicle_attitude;
    vehicle_angular_velocity = est.vehicle_angular_velocity;
    vehicle_acceleration = est.vehicle_acceleration;
end
