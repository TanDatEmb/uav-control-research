function parameters = estimatorParams(gyro_filter_on, gravity_m_s2, gains)
%ESTIMATORPARAMS Parameter struct of estimator.truthToEstimate and its Init, from fields of p and k of models.loopSetup.
    parameters = struct("gyro_filter_on", gyro_filter_on, "IMU_GYRO_CUTOFF", gains.IMU_GYRO_CUTOFF, ...
        "IMU_DGYRO_CUTOFF", gains.IMU_DGYRO_CUTOFF, "gravity_m_s2", gravity_m_s2);
end
