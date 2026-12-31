function report = controlQuality(log)
%CONTROLQUALITY How well a flight followed its setpoints, loop by loop, for any controller (issue #370).
%   report = eval.controlQuality(log) reads a run_flight log: estimate, setpoint and actuator topics only, never a groundtruth
%   topic (AGENTS.md rule 7). It gives numbers, no total score and no pass limit. Only the time in flight counts: takeoff
%   state flight and no ground contact. Fields:
%     loops   1x12: rate, attitude, velocity and position, three axes each (roll, pitch, yaw or north, east, down):
%       kind, axis, unit    "rate" (deg/s), "attitude" (deg), "velocity" (m/s) or "position" (m); 1 to 3
%       look_back_s         length of the step response
%       step                eval.averageStepResponse of setpoint to estimate, one or two elements
%       error_rms, error_mean, error_max   estimate minus setpoint in flight, in unit; max is of the magnitude, NaN without a setpoint
%       least               smallest setpoint change that counts as motion (unit); set_range: greatest minus least setpoint in flight
%       moving_pct          share of the flight in which the setpoint moved by more than least in the last 2 s, or in the 3 s before
%       hold_rms, move_rms  RMS of the error while the setpoint holds and while it moves (NaN without such time)
%       lag_s               delay of the estimate behind the setpoint while it moves: the delay of the setpoint that fits the estimate
%                           best, 0 to 1.5 s in steps of 10 ms; Inf if it is the greatest, NaN with less than 3 s of motion
%       trace               time_s, setpoint, estimate, error at 10 Hz, NaN where the loop does not run (for the tracking page)
%     flight_s              time in flight, s
%     saturated_pct         flight time with a motor command at 0 or 1, percent
%     torque_missed_pct     flight time in which the allocator did not reach the torque setpoint, percent
%     motor_movement        mean over the motors of the sum of all changes of the command (0 to 1), per second of flight
%     torque_rms            RMS of the torque setpoint, roll, pitch, yaw (normalised)
%     timeline              time_s, flying, at_limit (a motor at 0 or 1) and torque_missed, logical, at 10 Hz
%   Setpoints: rates_sp, vehicle_attitude_setpoint, vel_sp and trajectory_setpoint, as the controller received them. A mission that
%   smooths its commands gives the response to the smoothed one. The setpoints of the inner loops are made by the outer
%   loops, so strong wind also moves them; eval.averageStepResponse gives no curve when that dominates.
%   Error id: eval:input (a signal is missing).
    names = ["takeoff_status", "vehicle_angular_velocity", "rates_sp", "vehicle_attitude", "vehicle_attitude_setpoint", ...
        "vehicle_local_position", "vel_sp", "trajectory_setpoint", "actuator_motors", "torque_sp", "torque_setpoint_achieved"];
    if ~isfield(log, "signals") || ~all(isfield(log.signals, names))
        error("eval:input", "log.signals must hold %s.", join(names, ", "));
    end
    s = log.signals;
    gyro = s.vehicle_angular_velocity; clock = seconds(gyro.Time);
    step = median(diff(clock)); clock = clock(1) + (0:floor((clock(end) - clock(1)) / step + 1e-6))' * step;   % an even grid at the rate of the estimator
    flying = hold(s.takeoff_status, double(s.takeoff_status.takeoff_state)) >= 5;
    if isfield(s, "vehicle_land_detected")
        ground = s.vehicle_land_detected;
        flying = flying & hold(ground, double(ground.ground_contact | ground.maybe_landed | ground.landed)) == 0;
    end
    target = s.trajectory_setpoint; attitudeSp = s.vehicle_attitude_setpoint;
    commands = hold(target, [target.position, target.velocity, target.acceleration, target.yaw, target.yawspeed]);
    direct = ~any(isfinite(commands(:, 1:9)), 2);   % the mission sets the attitude itself, the position controller is off
    turn = @(q) frames.radToDeg(unwrap(frames.quatToEuler(q')'));   % one row per sample, no jump at 180 deg
    angle = hold(s.vehicle_attitude, turn(s.vehicle_attitude.q));
    angleSp = hold(attitudeSp, turn(attitudeSp.q_d));
    angleSp = angleSp - 360 * round((angleSp - angle) / 360);   % the turn nearest to the vehicle: the way a controller goes
    place = s.vehicle_local_position;
    % When the mission moved what each loop follows: tilt answers the horizontal commands of both axes (the heading is
    % not used, so wind across a command north can count as commanded), yaw only its own.
    commands = round([commands, angleSp .* direct], 6); commands(isnan(commands)) = 1e9;   % not set: a change to it is also a command
    moved = [false(1, 14); diff(commands) ~= 0];
    north = any(moved(:, [1 4 7]), 2); east = any(moved(:, [2 5 8]), 2);
    down = any(moved(:, [3 6 9]), 2) | [false; diff(flying) == 1];   % and the take-off
    tilt = north | east | any(moved(:, 12:13), 2); heading = any(moved(:, [10 11 14]), 2);
    turned = [tilt, tilt, heading]; carried = [north, east, down];
    rows = { ...
        "rate", "deg/s", [1 1 2], 1, frames.radToDeg(hold(s.rates_sp, values(s.rates_sp))), frames.radToDeg(hold(gyro, gyro.xyz)), false(size(clock)), turned; ...
        "attitude", "deg", [2 2 5], 0.3, angleSp, angle, false(size(clock)), turned; ...
        "velocity", "m/s", [5 5 5], 0.05, hold(s.vel_sp, values(s.vel_sp)), hold(place, [place.vx, place.vy, place.vz]), direct, carried; ...
        "position", "m", [7 7 7], 0.05, hold(target, target.position), hold(place, [place.x, place.y, place.z]), direct, carried};
    report.loops = struct("kind", {}, "axis", {}, "unit", {}, "look_back_s", {}, "step", {}, "error_rms", {}, "error_mean", {}, "error_max", {}, ...
        "least", {}, "set_range", {}, "moving_pct", {}, "hold_rms", {}, "move_rms", {}, "lag_s", {}, "trace", {});
    show = max(1, round(0.1 / step));   % the traces for the tracking page are kept at 10 Hz
    for k = 1:size(rows, 1)
        [kind, unit, look, least, sp, est, off, told] = rows{k, :};
        for axis = 1:3
            use = flying & ~off & isfinite(sp(:, axis)) & isfinite(est(:, axis));
            e = est(use, axis) - sp(use, axis);
            if isempty(e), e = NaN; end
            % How much the setpoint moved, and the error while it moves (its range over the last 2 s above least, and 3 s after that)
            sps = sp(:, axis); sps(~use) = NaN;
            before = max(1, round(2 / step)); after = round(3 / step);
            moved = movmax(sps, [before 0], "omitnan") - movmin(sps, [before 0], "omitnan") > least;
            moving = movmax(double(moved), [after 0]) > 0 & use;
            err = est(:, axis) - sps;
            keep = (1:show:numel(clock))'; on = use(keep); sp_k = sps(keep); es_k = est(keep, axis); sp_k(~on) = NaN; es_k(~on) = NaN;
            report.loops(end + 1) = struct("kind", kind, "axis", axis, "unit", unit, "look_back_s", look(axis), ...
                "step", eval.averageStepResponse(clock, sp(:, axis), est(:, axis), use, told(:, axis), look(axis), least), ...
                "error_rms", rms(e), "error_mean", mean(e), "error_max", max(abs(e)), "least", least, ...
                "set_range", range_(sps(use)), "moving_pct", 100 * nnz(moving) / nnz(use), ...
                "hold_rms", rms(err(use & ~moving)), "move_rms", rms(err(moving)), "lag_s", delay_(sps, est(:, axis), moving, step), ...
                "trace", struct("time_s", clock(keep), "setpoint", sp_k, "estimate", es_k, "error", es_k - sp_k));
        end
    end

    motors = hold(s.actuator_motors, s.actuator_motors.control);
    motors = motors(flying, any(isfinite(motors(flying, :)), 1));
    torque = hold(s.torque_sp, values(s.torque_sp));
    reached = hold(s.torque_setpoint_achieved, double(values(s.torque_setpoint_achieved)));
    report.flight_s = nnz(flying) * step;
    report.saturated_pct = 100 * mean(any(motors <= 1e-9 | motors >= 1 - 1e-9, 2));
    report.torque_missed_pct = 100 * mean(reached(flying) == 0);
    report.motor_movement = mean(sum(abs(diff(motors)), 1, "omitmissing")) / report.flight_s;
    report.torque_rms = rms(torque(flying, :), 1);
    % What the motors did over the flight, for the strip of the tracking page (a short event stays visible at 10 Hz)
    lim = hold(s.actuator_motors, s.actuator_motors.control); lim = lim(:, any(isfinite(lim(flying, :)), 1));
    atLimit = movmax(double(flying & any(lim <= 1e-9 | lim >= 1 - 1e-9, 2)), [0 show - 1]);   % bin i: the time from its stamp to the next
    missedNow = movmax(double(flying & reached == 0), [0 show - 1]);
    keep = (1:show:numel(clock))';
    report.timeline = struct("time_s", clock(keep), "flying", flying(keep), "at_limit", atLimit(keep) > 0, "torque_missed", missedNow(keep) > 0);

    function v = hold(tt, data)
        % The latest sample of a topic at every time of the grid.
        t = seconds(tt.Time);
        if isscalar(t), v = repmat(data(1, :), numel(clock), 1); return, end
        [t, first] = unique(t);
        v = interp1(t, data(first, :), clock + 1e-9, "previous", "extrap");
        v(clock + 1e-9 < t(1), :) = NaN;   % not known yet
    end
end

function d = delay_(setpoint, estimate, moving, step)
    % The delay of the setpoint that fits the estimate best, over the samples in which the setpoint moves and was known for the whole look-back.
    shifts = unique(round((0:0.01:1.5) / step)); d = NaN;
    if numel(shifts) < 2, return, end
    known = movsum(double(~isfinite(setpoint)), [shifts(end) 0]) == 0;
    at = find(moving & known & isfinite(estimate)); at = at(at > shifts(end));
    if numel(at) * step < 3, return, end
    at = at(1:max(1, floor(numel(at) / 20000)):end);   % 20000 samples are enough for a delay of 10 ms
    y = estimate(at); cost = zeros(size(shifts));
    for k = 1:numel(shifts), cost(k) = mean((y - setpoint(at - shifts(k))) .^ 2); end
    [~, best] = min(cost);
    d = shifts(best) * step;
    if best == numel(shifts), d = Inf; end
end

function r = range_(x)
    if isempty(x), r = NaN; else, r = max(x) - min(x); end
end

function v = values(tt)
    % A plain signal is logged under Data, a bus of three angles by name.
    if ismember("Data", tt.Properties.VariableNames), v = tt.Data; else, v = [tt.roll, tt.pitch, tt.yaw]; end
end
