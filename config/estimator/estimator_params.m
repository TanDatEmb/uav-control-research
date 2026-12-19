function entries = estimator_params()
%ESTIMATOR_PARAMS Switches of the ideal estimator estimator.truthToEstimate (one dictionary entry).
%   gyro_filter_on: true applies PX4's vehicle_angular_velocity filters (IMU_GYRO_CUTOFF, IMU_DGYRO_CUTOFF from
%   config/ctrl/px4_default_gains.m) to the rates and the angular acceleration; false passes the truth through
%   bit for bit (used by tests and by the controller-isolation runs). Not a PX4 parameter, so snake_case (ADR-0004 D25).
    entries.estimator_params = struct( ...
        "gyro_filter_on", true);
end
