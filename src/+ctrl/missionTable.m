function m = missionTable(arm_time_s, segments)
%MISSIONTABLE The segments of a mission as arrays for ctrl.missionSetpoint, checked.
%   m = ctrl.missionTable(arm_time_s, segments) takes the arming time (s) and a struct array, one element per segment:
%     start_s              s, 0 for the first segment, ascending (on a 20 ms tick, models.loopSetup); holds until the next one starts
%     position_m           3x1 m NED from the origin, NaN = not controlled
%     velocity_m_s         3x1 m/s NED, NaN = not controlled; added to the position loop where both are set, as in PX4
%     acceleration_m_s2    3x1 m/s^2 NED, NaN = not controlled; feed-forward where a position or velocity is set
%     yaw_rad              rad
%     origin               "home" (vehicle position at the start of the flight) or "here" (at the start of the segment)
%     shaped               true: ctrl.gotoStep moves to the position with limited acceleration and jerk (PX4 goto_setpoint);
%                          false: the setpoint steps, as PX4 takes an offboard trajectory_setpoint
%                          Use a smoothed (shaped) segment for a large heading change: yaw_rad then moves within
%                          MPC_YAWRAUTO_MAX and MPC_YAWRAUTO_ACC, which keeps the motors off their limits. A direct step of
%                          yaw_rad (shaped false) is for step response tests.
%     attitude_rad         3x1 rotation vector from level and north, or NaN(3, 1); set = an attitude segment, position
%                          control open, the other setpoints NaN
%     thrust               normalised collective thrust of an attitude segment, above 0 to 1, up; NaN otherwise
%   Every axis needs a position, velocity or acceleration, x and y the same ones (PositionControl::_inputValid). The first
%   segment is no attitude segment: ctrl.takeoffStep needs a setpoint of the position controller. A shaped segment sets the three
%   positions and nothing else.
%   m has no NaN: *_on (logical) marks the values that are set, the others are 0.
%   Error id: ctrl:params.
    n = numel(segments);
    if n < 1 || ~isscalar(arm_time_s) || ~isfinite(arm_time_s) || arm_time_s < 0
        error("ctrl:params", "a mission needs at least one segment and an arming time >= 0.");
    end
    start = [segments.start_s];
    if numel(start) ~= n || ~all(isfinite(start)) || start(1) ~= 0 || any(diff(start) <= 0)
        error("ctrl:params", "start_s must be ascending from 0.");
    end
    position = [segments.position_m];
    velocity = [segments.velocity_m_s];
    acceleration = [segments.acceleration_m_s2];
    attitude = [segments.attitude_rad];
    thrust = [segments.thrust];
    yaw = [segments.yaw_rad];
    if ~isequal(size(position), size(velocity), size(acceleration), size(attitude), [3 n]) || numel(yaw) ~= n || numel(thrust) ~= n
        error("ctrl:params", "every segment needs 3x1 setpoints, a scalar yaw_rad and a scalar thrust.");
    end
    if any(isinf([position; velocity; acceleration; attitude; yaw; thrust]), "all")
        error("ctrl:params", "a setpoint must be finite or NaN.");
    end
    tilted = any(~isnan(attitude), 1);
    shaped = [segments.shaped];
    origin = [segments.origin];
    if ~islogical(shaped) || numel(shaped) ~= n || ~isstring(origin) || numel(origin) ~= n || ~all(ismember(origin, ["home", "here"]))
        error("ctrl:params", "shaped must be logical and origin ""home"" or ""here"".");
    end
    q = repmat([1; 0; 0; 0], 1, n);
    for i = 1:n
        on = ~isnan([position(:, i), velocity(:, i), acceleration(:, i)]);
        if tilted(i)
            ok = i > 1 && ~any(on, "all") && all(~isnan(attitude(:, i))) && thrust(i) > 0 && thrust(i) <= 1 && ~shaped(i);
            if ok, q(:, i) = frames.quatFromRotationVector(attitude(:, i)); end
        else
            ok = all(any(on, 2)) && isequal(on(1, :), on(2, :)) && ~isnan(yaw(i)) && isnan(thrust(i)) ...
                && (~shaped(i) || (all(on(:, 1)) && ~any(on(:, 2:3), "all")));
        end
        if ~ok
            error("ctrl:params", "segment %d: the setpoints do not fit together (help ctrl.missionTable).", i);
        end
    end
    m = struct("arm_time_s", arm_time_s, "start_s", start, "position_m", zeroed(position), "position_on", ~isnan(position), ...
        "velocity_m_s", zeroed(velocity), "velocity_on", ~isnan(velocity), "acceleration_m_s2", zeroed(acceleration), ...
        "acceleration_on", ~isnan(acceleration), "yaw_rad", zeroed(yaw), "from_here", origin == "here", "shaped", shaped, ...
        "attitude_on", tilted, "q_d", q, "thrust", zeroed(thrust));
end

function x = zeroed(x)
    x(isnan(x)) = 0;
end
