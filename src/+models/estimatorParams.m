function parameters = estimatorParams(p, k)
%ESTIMATORPARAMS Parameter struct of estimator.truthToEstimate and its Init, from p and k of models.loopSetup.
    parameters = struct("gyro_filter_on", p.gyro_filter_on, "IMU_GYRO_CUTOFF", k.gains.IMU_GYRO_CUTOFF, ...
        "IMU_DGYRO_CUTOFF", k.gains.IMU_DGYRO_CUTOFF, "gravity_m_s2", p.vehicle.gravity_m_s2);
end
