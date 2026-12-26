function result = mission_touchdown(c)
%MISSION_TOUCHDOWN Experiment 3 of docs/live/math_mission.m: the three steps of the land detector; c from mission_data.
%   Fields: time (s, from the touchdown), flags (3xN: contact, probably landed, landed), theory (s, equation (10)).
    r = mission_results(c);
    g = c.gains;
    time = -0.5:c.dt3:1.6 * r.landed;
    s = ctrl.landDetectorInit(g, true);
    filters = models.estimatorParams(false, c.g, g);
    target = struct("timestamp", uint64(0), "position", [0; 0; NaN], "velocity", [NaN; NaN; g.MPC_LAND_SPEED], ...
        "acceleration", NaN(3, 1), "yaw", 0, "yawspeed", NaN);
    result = struct("time", time, "flags", zeros(3, numel(time)), "theory", r.landed);
    for n = 1:numel(time)
        air = time(n) < 0;
        x = [zeros(5, 1); g.MPC_LAND_SPEED * air; 1; zeros(6, 1)];
        est = estimator.truthToEstimate(plant.truthTopics(x, zeros(13, 1), time(n) - time(1)), estimator.truthToEstimateInit(filters), filters, c.dt3);
        thrust = struct("timestamp", uint64(0), "timestamp_sample", uint64(0), "xyz", [0; 0; -(g.MPC_THR_MIN + air * (g.MPC_THR_HOVER - g.MPC_THR_MIN))]);
        [land, s] = ctrl.landDetector(est.vehicle_local_position, est.vehicle_angular_velocity, est.vehicle_acceleration, thrust, target, true, NaN, s, g);
        result.flags(:, n) = [land.ground_contact; land.maybe_landed; land.landed];
    end
    clf
    stairs(time, (result.flags + [0; 1.5; 3])', LineWidth=1.5)
    xline(r.landed, "k:", LineWidth=1.3)
    yticks([0.5 2 3.5])
    yticklabels(["Contact" "Probably landed" "Landed"])
    xlabel("Time after the touchdown (s)")
    grid on
end
