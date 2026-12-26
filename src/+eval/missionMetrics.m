function m = missionMetrics(mission, log)
%MISSIONMETRICS Step response of every measured segment of a flight in segments (issue #319).
%   m = eval.missionMetrics(mission, log) takes the mission (config/scenario/mission_step_responses.m, field measure per
%   segment) and the run_loop log, and returns a struct array, one element per segment with measure > 0:
%     segment          index of the segment
%     quantity         "attitude" (rad), "position" (m), "velocity" (m/s) or "acceleration" (m/s^2): the setpoint that is set
%                      on the axis, the first of these
%     axis             1 to 3: x, y, z NED, or roll, pitch, yaw
%     step             setpoint minus the value at the start of the segment, unit of quantity
%     rise_s, overshoot_pct, settle_s   eval.stepMetrics over the segment, for the way from the value at its start
%     error_pct        abs(steady state / step - 1), percent
%   log.time_s must be evenly spaced and the segments start on a 20 ms tick, as models.loopSetup asks. The acceleration is the difference of the velocity over 20 ms, centred, so it leads by up to 10 ms. Yaw is not unwrapped: a yaw step must not cross
%   +-180 deg. Error id: eval:input (a segment to measure without a step, or as eval.stepMetrics).
    t = log.time_s;
    dt = t(2) - t(1);
    half = max(round(0.01 / dt), 1);
    home = log.state(1, 1:3)';
    starts = [mission.segments.start_s, t(end)];
    m = struct("segment", {}, "quantity", {}, "axis", {}, "step", {}, "rise_s", {}, "overshoot_pct", {}, "settle_s", {}, ...
        "error_pct", {});
    for i = find([mission.segments.measure] > 0)
        s = mission.segments(i);
        axis = s.measure;
        first = find(t >= starts(i) - dt / 2, 1);
        if ~isnan(s.attitude_rad(axis))
            quantity = "attitude";
            y = eulerAngle(log.state(:, 7:10), axis);
            target = eulerAngle(frames.quatFromRotationVector(s.attitude_rad)', axis);
        elseif ~isnan(s.position_m(axis))
            quantity = "position";
            y = log.state(:, axis);
            origin = home;
            if s.origin == "here", origin = log.state(first, 1:3)'; end
            target = origin(axis) + s.position_m(axis);
        elseif ~isnan(s.velocity_m_s(axis))
            quantity = "velocity";
            y = log.state(:, 3 + axis);
            target = s.velocity_m_s(axis);
        else
            quantity = "acceleration";
            v = log.state(:, 3 + axis);
            row = (1:numel(t))';
            after = min(row + half, numel(t));
            before = max(row - half, 1);
            y = (v(after) - v(before)) ./ (t(after) - t(before));
            target = s.acceleration_m_s2(axis);
        end
        from = y(first);
        if quantity == "acceleration", from = y(max(first - half, 1)); end   % all before the step
        step = target - from;
        if ~(abs(step) > 0)
            error("eval:input", "segment %d has no step to measure.", i);
        end
        last = find(t < starts(i + 1) - dt / 2, 1, "last");
        if quantity == "acceleration", last = last - half; end   % the difference must not reach into the next segment
        r = eval.stepMetrics(t, sign(step) * (y - from), t(first), t(last));
        m(end + 1) = struct("segment", i, "quantity", quantity, "axis", axis, "step", step, "rise_s", r.rise_s, ...
            "overshoot_pct", r.overshoot_pct, "settle_s", r.settle_s, "error_pct", 100 * abs(r.steady_state / abs(step) - 1)); %#ok<AGROW>
    end
end

function angle = eulerAngle(q, axis)
    e = frames.quatToEuler(q');
    angle = e(axis, :)';
end
