function position = ideal_position(x, time, gravity, gains, dt)
%IDEAL_POSITION vehicle_local_position of the ideal estimator for a plant state, for the experiments of docs/live.
%   x 13x1 plant state (NED, FRD), time s, gravity m/s^2, gains of models.loopSetup, dt s. No filter, no noise.
    filters = models.estimatorParams(false, gravity, gains);
    est = estimator.truthToEstimate(plant.truthTopics(x, zeros(13, 1), time), estimator.truthToEstimateInit(filters), filters, dt);
    position = est.vehicle_local_position;
end
