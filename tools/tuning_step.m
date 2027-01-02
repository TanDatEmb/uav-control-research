function r = tuning_step(m, d, step, size, gains)
%TUNING_STEP Fly one test step on the full model and measure the response (issue #356).
%   r = tuning_step(m, d, step, size, gains): m is the open model, d the description of the controller (tools/px4_tuning.m), step one
%   element of d.steps, size the step in step.unit, gains a struct with all parameters. The flight takes off, holds and then
%   makes one raw step, with the model levels of the open model. The open model keeps its own values (tools/sim_flight.m).
%   r: time_s from the step, command and response in step.unit from the value before the step, unit, rise_s, overshoot_pct and
%   settle_s (eval.missionMetrics), touched_s (when the vehicle touched the ground during the step, NaN: it did not), wait_s (time of the simulation on the clock) and log (tools/run_flight.m).
%   Error ids: tuning:limit, and those of tools/tuning_fly.m.
    if ~(isa(size, "double") && isscalar(size) && isreal(size) && size > 0 && size <= step.max), error("tuning:limit", "The step must be above 0 and at most %g %s.", step.max, step.unit); end
    path_ = path;
    restorePath = onCleanup(@() path(path_));
    addpath(genpath(fullfile(fileparts(fileparts(mfilename("fullpath"))), "config")));
    hold = [0; 0; -d.height_m];         % m NED
    before = d.before_step_s(gains);    % s: takeoff and hold
    switch step.kind
        case "position"
            change = zeros(3, 1);
            change(step.axis) = size;
            if step.axis == 3, change = -change; end   % up
            last = {10, "position_m", hold + change};
        case "heading"
            last = {10, "position_m", hold, "yaw_rad", frames.degToRad(size)};
        case "attitude"
            tilt = zeros(3, 1);
            tilt(step.axis) = frames.degToRad(size);
            % About the weight of the vehicle that flies. Not MPC_THR_HOVER of the gains: no controller holds the height in this step,
            % and with the value of a lighter vehicle this one sinks to the ground within the step.
            vehicle = vehicle_state(m);
            if isempty(vehicle)
                [~, ~, ~, k] = models.firstFlightSetup();
                hover = k.gains.MPC_THR_HOVER;
            else
                hover = vehicle_derived(vehicle_description(), vehicle.values).hover_thrust;
            end
            last = {4, "attitude_rad", tilt, "thrust", min(1, hover / cos(norm(tilt(1:2))))};
    end
    mission = flight_timeline({before, "position_m", hold}, [last, {"measure", step.axis}]);
    log = tuning_fly(m, d, mission, gains);
    metric = eval.missionMetrics(mission, log);
    in = log.time_s >= before - 0.5 & log.time_s < mission.duration_s - 1e-9;   % the samples of the segment, as eval.missionMetrics takes them
    t = log.time_s(in) - before;
    angles = frames.radToDeg(unwrap(frames.quatToEuler(log.state(in, 7:10)')'));
    switch step.kind
        case "position", y = log.state(in, step.axis) * (1 - 2 * (step.axis == 3));
        case "heading", y = angles(:, 3);
        case "attitude", y = angles(:, step.axis);
    end
    y = y - y(find(t >= -1e-9, 1));
    ground = log.signals.in_contact;
    touched = seconds(ground.Properties.RowTimes(find(any(ground{:, 1}, 2) & seconds(ground.Properties.RowTimes) >= before, 1))) - before;
    if isempty(touched), touched = NaN; end
    r = struct("time_s", t, "command", size * (t >= -1e-9), "response", y, "unit", step.unit, "rise_s", metric.rise_s, ...
        "overshoot_pct", metric.overshoot_pct, "settle_s", metric.settle_s, "wait_s", log.sim_time_s, "touched_s", touched, "log", log);
end
