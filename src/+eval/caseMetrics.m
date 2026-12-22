function m = caseMetrics(c, cfg, log, contact, motor)
%CASEMETRICS Metrics of one campaign case (issue #99); names as in the metric column of docs/requirements.csv.
%   m = eval.caseMetrics(c, cfg, log, contact, motor) takes the case (config/scenario/), its cfg (tools/case_config.m) and the run_loop or
%   run_flight log; contact and motor (config/vehicle/ parameters) are read by full_flight only. Fields by c.kind:
%     attitude_step   rise_s, overshoot_pct, settle_s, steady_error_deg, cross_axis_deg (largest angle about the other axes);
%                     one attitude event about one body axis
%     position_step   xy_settle_s, xy_overshoot_pct (a step in the horizontal plane) or z_settle_s, z_overshoot_pct, of the
%                     distance along the step (eval.stepMetrics), and xy_error_pct or z_error_pct, the steady-state error in
%                     percent of the step; one position event along one axis
%     hover           position_error_max_m and attitude_error_max_deg over the run, peak_deviation_m and late_deviation_m:
%                     largest distance from position_ned_m after the start and from c.settled_from_s on
%     full_flight     the fields of eval.flightMetrics, and run_time_s for a run on the model (wall time of sim, s)
%   Error id: eval:input.
    t = log.time_s;
    switch c.kind
        case "attitude_step"
            step = c.events([c.events.type] == "attitude");
            axis = find([step.attitude_rad] ~= 0);
            if ~isscalar(step) || ~isscalar(axis)
                error("eval:input", "an attitude_step case needs one attitude event about one axis.");
            end
            target = frames.radToDeg(step.attitude_rad(axis));
            angles = frames.radToDeg(frames.quatToEuler(log.state(:, 7:10)'))';
            response = eval.stepMetrics(t, sign(target) * angles(:, axis), step.start_s);
            m = struct("rise_s", response.rise_s, "overshoot_pct", response.overshoot_pct, "settle_s", response.settle_s, ...
                "steady_error_deg", abs(response.steady_state - abs(target)), ...
                "cross_axis_deg", max(abs(angles(:, setdiff(1:3, axis))), [], "all"));
        case "position_step"
            step = c.events([c.events.type] == "position");
            axis = find([step.offset_ned_m] ~= 0);
            if ~isscalar(step) || ~isscalar(axis)
                error("eval:input", "a position_step case needs one position event along one axis.");
            end
            target = step.offset_ned_m(axis);
            response = eval.stepMetrics(t, sign(target) * (log.state(:, axis) - c.position_ned_m(axis)), step.start_s);
            if axis == 3
                prefix = "z_";
            else
                prefix = "xy_";
            end
            m = struct(prefix + "error_pct", 100 * abs(response.steady_state / abs(target) - 1));
            m.(prefix + "settle_s") = response.settle_s;
            m.(prefix + "overshoot_pct") = response.overshoot_pct;
        case "hover"
            whole = eval.hoverMetrics(t, log.state, c.position_ned_m, [1; 0; 0; 0], [t(1) t(end)]);
            distance = vecnorm(log.state(:, 1:3) - c.position_ned_m', 2, 2);
            late = eval.neverExceeds(t, distance, Inf, [c.settled_from_s t(end)]);
            m = struct("position_error_max_m", whole.position_error_max_m, ...
                "attitude_error_max_deg", frames.radToDeg(whole.attitude_error_max_rad), ...
                "peak_deviation_m", max(distance), "late_deviation_m", late.worst_value);
        case "full_flight"
            if isfield(log, "signals")   % run_flight
                detector = log.signals.vehicle_land_detected;
                m = eval.flightMetrics(cfg, log, seconds(detector.Time), detector.landed, contact, motor);
                m.run_time_s = log.sim_time_s;
            else
                m = eval.flightMetrics(cfg, log, t, log.landed, contact, motor);
            end
        otherwise
            error("eval:input", "unknown case kind %s.", c.kind);
    end
end
