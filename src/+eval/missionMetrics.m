function [m, holds] = missionMetrics(mission, log)
%MISSIONMETRICS Step response of every measured segment of a flight in segments, and the deviation in its holds (issue #319, #371).
%   m = eval.missionMetrics(mission, log) takes the mission (config/scenario/mission_step_responses.m) and the run_loop log, and
%   returns a struct array, one element per segment and axis in its field measure (0 = none, or a row vector of axes):
%     segment          index of the segment
%     quantity         "attitude" (rad), "position" (m), "velocity" (m/s) or "acceleration" (m/s^2): the setpoint that is set
%                      on the axis, the first of these; "heading" (rad) for axis 4
%     axis             1 to 3: x, y, z NED, or roll, pitch, yaw in an attitude segment; 4: yaw_rad of another segment
%     step             setpoint minus the value at the start of the segment, unit of quantity; for a yaw angle the shorter turn
%     rise_s, overshoot_pct, settle_s   eval.stepMetrics over the segment, for the way from the value at its start; NaN, NaN
%                      and Inf when the vehicle does not end in the direction of the step
%     error_pct        abs(steady state / step - 1), percent
%     coupling_m       largest change on the axes whose position setpoint is the one of the segment before; NaN without such an axis
%     coupling_heading_rad   the same for the heading
%   [m, holds] = ... also returns one element per segment that has the same setpoints as the one before it, counted from home and not
%   an attitude: what a push or the wind does there.
%     segment          index of the segment
%     position_max_m, position_rms_m      distance from the setpoint over the axes with a position setpoint
%     speed_max_m_s, speed_rms_m_s        the same for the velocity setpoints; NaN where none is set
%     heading_max_rad  largest heading error
%     recovery_position_s, recovery_speed_s, recovery_heading_s   time from the start of the segment after which that error
%                      stays within 10 % of its largest value; Inf if it does not, NaN without an error. Of use after one push,
%                      for the errors that it causes: 10 % of a tiny error or of a noisy one says nothing.
%   log.time_s must be evenly spaced and the segments start on a 20 ms tick, as models.loopSetup asks. The acceleration is the
%   difference of the velocity over 20 ms, centred, so it leads by up to 10 ms. Yaw is unwrapped; a vehicle that
%   takes the longer way round to a heading counts as one that ends in the wrong direction.
%   Error id: eval:input (a segment to measure without a step, a log that ends before the last segment, or as eval.stepMetrics).
    t = log.time_s;
    dt = t(2) - t(1);
    half = max(round(0.01 / dt), 1);
    home = log.state(1, 1:3)';
    segments = mission.segments;
    starts = [segments.start_s, t(end)];
    euler = frames.quatToEuler(log.state(:, 7:10)')';
    heading = unwrap(euler(:, 3));
    if t(end) <= segments(end).start_s, error("eval:input", "the log ends before the last segment starts."); end
    m = struct("segment", {}, "quantity", {}, "axis", {}, "step", {}, "rise_s", {}, "overshoot_pct", {}, "settle_s", {}, ...
        "error_pct", {}, "coupling_m", {}, "coupling_heading_rad", {});
    holds = struct("segment", {}, "position_max_m", {}, "position_rms_m", {}, "speed_max_m_s", {}, "speed_rms_m_s", {}, ...
        "heading_max_rad", {}, "recovery_position_s", {}, "recovery_speed_s", {}, "recovery_heading_s", {});
    for i = 1:numel(segments)
        s = segments(i);
        first = find(t >= starts(i) - dt / 2, 1);
        last = find(t < starts(i + 1) - dt / 2, 1, "last");
        if i > 1 && sameSetpoints(segments(i - 1), s)
            holds(end + 1) = holdMetrics(i, s, t(first:last), log.state(first:last, :), heading(first:last), home); %#ok<AGROW>
        end
        for axis = reshape(s.measure(s.measure > 0), 1, [])
            [quantity, y, target] = response(axis, s, log, euler, heading, home, first, half);
            from = y(first);
            stop = last;
            if quantity == "acceleration"
                from = y(max(first - half, 1));   % all before the step
                stop = last - half;               % the difference must not reach into the next segment
            end
            step = target - from;
            if quantity == "heading" || (quantity == "attitude" && axis == 3), step = shorterTurn(step); end
            if ~(abs(step) > 0)
                error("eval:input", "segment %d has no step to measure on axis %d.", i, axis);
            end
            way = sign(step) * (y - from);
            final = mean(way(t >= t(stop) - 2 - 1e-9 & t <= t(stop) + 1e-9));   % as eval.stepMetrics
            if final <= 0 && t(stop) - t(first) > 2   % a shorter window is an error of eval.stepMetrics
                r = struct("steady_state", final, "rise_s", NaN, "overshoot_pct", NaN, "settle_s", Inf);
            else
                r = eval.stepMetrics(t, way, t(first), t(stop));
            end
            across = NaN;
            turned = NaN;
            if i > 1, [across, turned] = coupling(segments(i - 1), s, log.state(first:last, 1:3), heading(first:last)); end
            m(end + 1) = struct("segment", i, "quantity", quantity, "axis", axis, "step", step, "rise_s", r.rise_s, ...
                "overshoot_pct", r.overshoot_pct, "settle_s", r.settle_s, "error_pct", 100 * abs(r.steady_state / abs(step) - 1), ...
                "coupling_m", across, "coupling_heading_rad", turned); %#ok<AGROW>
        end
    end
end

function [quantity, y, target] = response(axis, s, log, euler, heading, home, first, half)
    % The measured signal over the whole log and the setpoint of the segment on this axis.
    if axis == 4
        if any(~isnan(s.attitude_rad)), error("eval:input", "axis 4 is the heading outside attitude segments."); end
        quantity = "heading";
        y = heading;
        target = s.yaw_rad;
    elseif ~isnan(s.attitude_rad(axis))
        quantity = "attitude";
        y = euler(:, axis);
        if axis == 3, y = heading; end
        goal = frames.quatToEuler(frames.quatFromRotationVector(s.attitude_rad));
        target = goal(axis);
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
        t = log.time_s;
        v = log.state(:, 3 + axis);
        row = (1:numel(t))';
        after = min(row + half, numel(t));
        before = max(row - half, 1);
        y = (v(after) - v(before)) ./ (t(after) - t(before));
        target = s.acceleration_m_s2(axis);
    end
end

function [across, turned] = coupling(previous, s, position, heading)
    % Largest change on the axes and of the heading that the step should leave alone.
    across = NaN;
    turned = NaN;
    if any(~isnan([previous.attitude_rad; s.attitude_rad])), return, end
    still = previous.position_m == s.position_m;   % false for NaN
    if previous.origin == "home" && s.origin == "home" && any(still)
        across = max(abs(position(:, still) - position(1, still)), [], "all");
    end
    if abs(shorterTurn(s.yaw_rad - previous.yaw_rad)) < 1e-12, turned = max(abs(heading - heading(1))); end
end

function same = sameSetpoints(a, b)
    same = all(isnan([a.attitude_rad; b.attitude_rad])) && a.origin == "home" && b.origin == "home" && a.shaped == b.shaped ...
        && isequaln({a.position_m, a.velocity_m_s, a.acceleration_m_s2, a.yaw_rad}, ...
        {b.position_m, b.velocity_m_s, b.acceleration_m_s2, b.yaw_rad});
end

function h = holdMetrics(i, s, t, state, heading, home)
    place = ~isnan(s.position_m);
    moving = ~isnan(s.velocity_m_s);
    distance = vecnorm(state(:, place) - (home(place) + s.position_m(place))', 2, 2);
    speed = vecnorm(state(:, 3 + find(moving)) - s.velocity_m_s(moving)', 2, 2);
    if ~any(place), distance(:) = NaN; end
    if ~any(moving), speed(:) = NaN; end
    turn = abs(shorterTurn(heading - s.yaw_rad));
    h = struct("segment", i, "position_max_m", max(distance), "position_rms_m", sqrt(mean(distance .^ 2)), "speed_max_m_s", max(speed), ...
        "speed_rms_m_s", sqrt(mean(speed .^ 2)), "heading_max_rad", max(turn), ...
        "recovery_position_s", recovery(t, distance), "recovery_speed_s", recovery(t, speed), "recovery_heading_s", recovery(t, turn));
end

function r = recovery(t, off)
    outside = find(off > 0.1 * max(off), 1, "last");
    if isempty(outside)
        r = NaN;   % no deviation, or no setpoint to deviate from
    elseif outside == numel(t)
        r = Inf;
    else
        r = t(outside + 1) - t(1);
    end
end

function a = shorterTurn(a)
    a = mod(a + pi, 2 * pi) - pi;
end
