function result = mission_filters(c)
%MISSION_FILTERS Experiment 1 of docs/live/math_mission.m: a jump behind the two filters, theory and program; c from mission_data.
%   Fields: time (s), rate, acceleration (program), rate_theory, acceleration_theory (step response of equation (2), of the discrete filter).
    r = mission_results(c);
    time = (0:ceil(8 * max(r.delay_rate, r.delay_acceleration) / c.dt1)) * c.dt1;
    filters = models.estimatorParams(true, c.g, c.gains);
    s = estimator.truthToEstimateInit(filters);
    rest = plant.truthTopics([zeros(6, 1); 1; zeros(6, 1)], zeros(13, 1), 0);
    for n = 1:3
        [~, s] = estimator.truthToEstimate(rest, s, filters, c.dt1);
    end
    [result.rate, result.acceleration] = deal(zeros(size(time)));
    for n = 1:numel(time)
        topics = plant.truthTopics([zeros(6, 1); 1; zeros(3, 1); 1; 0; 0], [zeros(10, 1); 1; 0; 0], time(n));
        [est, s] = estimator.truthToEstimate(topics, s, filters, c.dt1);
        result.rate(n) = est.vehicle_angular_velocity.xyz(1);
        result.acceleration(n) = est.vehicle_angular_velocity.xyz_derivative(1);
    end
    result.time = time;
    w = 2 * pi * c.gains.IMU_GYRO_CUTOFF / sqrt(2);
    later = time + c.dt1 / 2;   % the sampled jump begins half a sample before the first sample
    result.rate_theory = 1 - exp(-w * later) .* (cos(w * later) + sin(w * later));
    result.acceleration_theory = 1 - (1 - c.dt1 / (r.delay_acceleration + c.dt1)).^(1:numel(time));   % in discrete time
    clf
    plot(1000 * time, result.rate_theory, "-", 1000 * time, result.acceleration_theory, "-", LineWidth=1.5)
    hold on
    few = unique(round(linspace(1, numel(time), 40)));
    plot(1000 * time(few), result.rate(few), "ko", 1000 * time(few), result.acceleration(few), "ks", MarkerSize=5)
    xlabel("Time after the jump (ms)")
    ylabel("Signal (1)")
    legend("Rate, theory", "Angular acceleration, theory", "Rate, program", "Angular acceleration, program", Location="southeast")
    grid on
end
