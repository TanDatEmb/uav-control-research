function [vehicle_local_position, vehicle_attitude, vehicle_angular_velocity, vehicle_acceleration, s] = estimatorStep(gt, s, p, k)
%ESTIMATORSTEP Block estimator: estimator.truthToEstimate with one output per topic. gt: struct of the truth topics.
    filter = struct("gyro_filter_on", p.gyro_filter_on, "IMU_GYRO_CUTOFF", k.gains.IMU_GYRO_CUTOFF, ...
        "IMU_DGYRO_CUTOFF", k.gains.IMU_DGYRO_CUTOFF, "gravity_m_s2", p.vehicle.gravity_m_s2);
    [est, s] = estimator.truthToEstimate(gt, s, filter, p.dt1);
    vehicle_local_position = est.vehicle_local_position;
    vehicle_attitude = est.vehicle_attitude;
    vehicle_angular_velocity = est.vehicle_angular_velocity;
    vehicle_acceleration = est.vehicle_acceleration;
end
