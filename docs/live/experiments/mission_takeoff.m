function result = mission_takeoff(c)
%MISSION_TAKEOFF Experiment 2 of docs/live/math_mission.m: the climb limit from arming to flight, theory and program; c from mission_data.
%   Fields: time (s, from arming), limit (program), theory (m/s, equation (7)), lift (s, equation (8) after the time at idle).
    r = mission_results(c);
    g = c.gains;
    time = 0:c.dt3:1.3 * (g.COM_SPOOLUP_TIME + g.MPC_TKO_RAMP_T);
    s = ctrl.takeoffStepInit(g, false);
    x = [zeros(6, 1); 1; zeros(6, 1)];
    target = struct("timestamp", uint64(0), "position", [0; 0; -5], "velocity", NaN(3, 1), "acceleration", NaN(3, 1), "yaw", 0, "yawspeed", NaN);
    limit = zeros(size(time));
    for n = 1:numel(time)
        lpos = plant.truthBuses(plant.truthTopics(x, zeros(13, 1), time(n)));
        [~, limit(n), s] = ctrl.takeoffStep(true, false, target, lpos, s, g, c.dt3);
    end
    share = min(max((time - g.COM_SPOOLUP_TIME) / g.MPC_TKO_RAMP_T, 0), 1);
    result = struct("time", time, "limit", limit, "theory", r.start + share * (g.MPC_Z_VEL_MAX_UP - r.start), "lift", g.COM_SPOOLUP_TIME + r.lift);
    few = unique(round(linspace(1, numel(time), 35)));
    tiledlayout(1, 2, TileSpacing="compact")
    nexttile
    plot(time, result.theory, "-", time(few), limit(few), "o", LineWidth=1.5, MarkerSize=5)
    xline(result.lift, "k:", LineWidth=1.3)
    xlabel("Time after arming (s)")
    ylabel("Limit of the climb speed (m/s)")
    legend("Theory (7)", "Program", Location="southoutside")
    grid on
    nexttile
    plot(time, 1 + g.MPC_Z_VEL_P_ACC * result.theory / c.g, LineWidth=1.5)
    xline(result.lift, "k:", LineWidth=1.3)
    yline(1, "k--")
    xlabel("Time after arming (s)")
    ylabel("Largest thrust/hover (1)")
    grid on
end
