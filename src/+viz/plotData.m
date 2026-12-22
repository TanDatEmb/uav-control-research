function panels = plotData(log)
%PLOTDATA The nine panels of the standard plot set as data (ADR-0006 D63): what viz.plotSet draws.
%   panels = viz.plotData(log) reads a run_flight log (log.signals, one timetable per logged signal) and returns a
%   1x9 struct array in PX4 Flight Review order, in degrees where a panel shows an angle:
%     title, ylabel   char text of the axes
%     series          struct array: name, kind ("estimate" or "setpoint"), t_s (column), y (rows by columns)
%     stairs          true for a discrete signal (phase, saturation)
%   It reads estimate, setpoint and actuator topics only: never log.state, never a groundtruth topic (AGENTS.md rule 7).
%   Every series is decimated by a fixed stride to about 4000 samples; same log => same data.
%   The signal names and shapes are those of tools/run_flight.m (the model of ADR-0006 today); another source needs
%   a log in that shape. Error id: viz:log (a required signal or column is missing).
    if ~isfield(log, "signals")
        error("viz:log", "log.signals is missing.");
    end
    s = log.signals;
    need = ["vehicle_attitude", "vehicle_attitude_setpoint", "vehicle_angular_velocity", "rates_sp", ...
        "vehicle_local_position", "trajectory_setpoint", "vel_sp", "thrust_sp", "torque_sp", ...
        "actuator_outputs_applied", "takeoff_status", "torque_setpoint_achieved"];
    for name = need
        if ~isfield(s, name)
            error("viz:log", "log.signals.%s is missing.", name);
        end
    end
    xyz = ["x", "y", "z"];
    att = s.vehicle_attitude; attSp = s.vehicle_attitude_setpoint;
    pos = s.vehicle_local_position; traj = s.trajectory_setpoint;
    angles = frames.radToDeg(frames.quatToEuler(att.q.')).';
    spAngles = frames.radToDeg(frames.quatToEuler(attSp.q_d.')).';
    p = newPanel("Attitude", "deg", false);
    names = ["roll", "pitch", "yaw"];
    for k = 1:3
        p.series = [p.series, serie(names(k), "estimate", att, angles(:, k)), serie(names(k) + " sp", "setpoint", attSp, spAngles(:, k))];
    end
    panels = p;

    rates = frames.radToDeg(column(s.vehicle_angular_velocity, "xyz"));
    ratesSp = frames.radToDeg(column(s.rates_sp, ["roll", "pitch", "yaw"]));
    panels(2) = threeAxes("Body rates", "deg/s", ["p", "q", "r"], s.vehicle_angular_velocity, rates, s.rates_sp, ratesSp);

    position = [pos.x, pos.y, pos.z];
    panels(3) = threeAxes("Position NED", "m", xyz, pos, position, traj, column(traj, "position"));
    velocity = [pos.vx, pos.vy, pos.vz];
    panels(4) = threeAxes("Velocity NED", "m/s", ["vx", "vy", "vz"], pos, velocity, s.vel_sp, column(s.vel_sp, "xyz"));

    thrust = column(s.thrust_sp, "xyz");
    panels(5) = oneSignal("Thrust setpoint", "1", ["x", "y", "z"], s.thrust_sp, thrust, "setpoint", false);
    torque = column(s.torque_sp, "xyz");
    panels(6) = oneSignal("Torque setpoint", "1", ["roll", "pitch", "yaw"], s.torque_sp, torque, "setpoint", false);

    out = s.actuator_outputs_applied;
    n = max(double(out.noutputs));
    labels = "motor " + string(1:n);
    panels(7) = oneSignal("Motor speeds", "rad/s", labels, out, out.output(:, 1:n), "estimate", false);
    panels(8) = oneSignal("Flight phase", "0 uninit 1 disarmed 2 spoolup 3 ready 4 rampup 5 flight", "takeoff_state", ...
        s.takeoff_status, double(s.takeoff_status.takeoff_state), "estimate", true);
    sat = s.torque_setpoint_achieved;
    panels(9) = oneSignal("Saturation", "1 torque setpoint not achieved", "saturated", sat, ...
        double(~logical(column(sat, "Data"))), "estimate", true);
end

function p = newPanel(titleText, unit, stairs)
    p = struct("title", string(titleText), "ylabel", string(unit), "stairs", stairs, ...
        "series", struct("name", {}, "kind", {}, "t_s", {}, "y", {}));
end

function p = threeAxes(titleText, unit, names, ttEst, est, ttSp, sp)
    p = newPanel(titleText, unit, false);
    for k = 1:3
        p.series = [p.series, serie(names(k), "estimate", ttEst, est(:, k)), serie(names(k) + " sp", "setpoint", ttSp, sp(:, k))];
    end
end

function p = oneSignal(titleText, unit, names, tt, y, kind, stairs)
    p = newPanel(titleText, unit, stairs);
    for k = 1:size(y, 2)
        p.series = [p.series, serie(names(k), kind, tt, y(:, k), stairs)];
    end
end

function s = serie(name, kind, tt, y, stairs)
    MaxPoints = 4000;
    % One decimated line: a fixed stride over the rows, the last sample kept.
    t = seconds(tt.Time);
    n = numel(t);
    stride = max(1, ceil(n / MaxPoints));
    idx = [1:stride:n, n];
    if nargin > 4 && stairs   % a discrete signal keeps every change, so a short pulse survives
        idx = [idx, find(any(diff(y, 1, 1) ~= 0, 2)).' + 1, find(any(diff(y, 1, 1) ~= 0, 2)).'];
    end
    idx = unique(idx);
    s = struct("name", string(name), "kind", string(kind), "t_s", t(idx), "y", y(idx, :));
end

function v = column(tt, name)
    % The values of a logged signal: a bus element by name, a plain signal under "Data".
    if all(ismember(name, tt.Properties.VariableNames))
        v = tt{:, cellstr(name)};
    elseif ismember("Data", tt.Properties.VariableNames)
        v = tt.Data;
    else
        error("viz:log", "a logged signal has neither %s nor Data.", strjoin(name, ", "));
    end
end
