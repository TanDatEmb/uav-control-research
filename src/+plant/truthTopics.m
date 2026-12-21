function gt = truthTopics(x, dx, t)
%TRUTHTOPICS The three *_groundtruth topics from the plant state (only the fields estimator.truthToEstimate reads).
%   gt = plant.truthTopics(x, dx, t): x the 13x1 plant state [pos NED; vel NED; q wxyz FRD to NED; rates FRD], dx its
%   derivative (plant.rigidBodyDerivative), t the time in s. Used by tools/run_loop.m and the model (issue #56).
    stamp = util.timeSToUs(t);
    gt = struct();
    gt.vehicle_local_position_groundtruth = struct("timestamp", stamp, "timestamp_sample", stamp, ...
        "x", x(1), "y", x(2), "z", x(3), "vx", x(4), "vy", x(5), "vz", x(6), "heading", frames.quatToYaw(x(7:10)), ...
        "ax", dx(4), "ay", dx(5), "az", dx(6));
    gt.vehicle_attitude_groundtruth = struct("timestamp", stamp, "timestamp_sample", stamp, "q", x(7:10));
    gt.vehicle_angular_velocity_groundtruth = struct("timestamp", stamp, "timestamp_sample", stamp, ...
        "xyz", x(11:13), "xyz_derivative", dx(11:13));
end
