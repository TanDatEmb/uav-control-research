function [vehicle_local_position, vehicle_attitude, vehicle_angular_velocity, vehicle_acceleration, s] = estimatorStep(gt, s, p, k)
%ESTIMATORSTEP Block estimator: estimator.truthToEstimate with one output per topic. gt: struct of the truth topics.
    [est, s] = estimator.truthToEstimate(gt, s, models.estimatorParams(p, k), p.dt1);
    vehicle_local_position = est.vehicle_local_position;
    vehicle_attitude = est.vehicle_attitude;
    vehicle_angular_velocity = est.vehicle_angular_velocity;
    vehicle_acceleration = est.vehicle_acceleration;
end
