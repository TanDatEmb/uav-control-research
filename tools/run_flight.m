function [log, flown] = run_flight(cfg, model)
%RUN_FLIGHT Run models/uav_first_flight.slx for a run_loop cfg and return its logs (issue #56).
%   log = run_flight(cfg) takes the cfg of tools/run_loop.m (profile inside cfg): a flight sequence from the ground, or a
%   start in the air with position control or an attitude timeline. cfg needs attitude_control. p, ic and k come from
%   models.firstFlightSetup(cfg) and replace those of the model workspace for this run only (tools/sim_flight.m), so
%   the model file never turns dirty. log = run_flight(cfg, model) runs another build of the model (a loaded model
%   name or an .slx file; tests build into a temporary folder).
%   log fields:
%     signals   struct, one timetable per logged signal of the model (bus elements as variables, time in s);
%     time_s, state, motor_cmd_rad_s, rotor_speed_rad_s: as in run_loop, at 4 kHz from t = 0; rotor_speed_rad_s is
%               taken one step later than the rotor block output, as run_loop logs it before the G0 step.
%     p_rotor   rotor geometry of this flight, for viz.replay3d(log, log.p_rotor);
%     motor_tilt_deg, motor_tilt_error_deg  1x4, tilt of the motors and its mounting error (cfg, default 0).
%     vehicle_name  name of the applied vehicle configuration (tools/vehicle_apply.m), "" for the one of config/;
%     sim_time_s  wall-clock time of sim, s.
%   With tilted motors it prints the MC_YAWRATE_K that keeps the yaw response (alloc.yawGainForTilt); it changes no gain.
%   [log, flown] = run_flight(...) also returns what the flight was flown with: flown.p and flown.k, the structs of the run (#358).
%   Error id: run_flight:config.
    if nargin < 2
        [in, p, ic, k] = flight_input(cfg);
    else
        [in, p, ic, k] = flight_input(cfg, model);
    end
    tilt = zeros(2, 4);
    names = ["motor_tilt_deg", "motor_tilt_error_deg"];
    for i = find(isfield(cfg, names))
        tilt(i, :) = cfg.(names(i));   % one angle for all or 1x4, checked by models.loopSetup
    end
    if any(tilt(1, :) ~= 0)
        printYawGain(cfg, p, k.gains.MC_YAWRATE_K, tilt(1, :));
    end
    clock = tic;
    out = sim_flight(in);
    elapsed = toc(clock);
    log = flight_log(out, p, ic);
    if nargin < 2, model = "uav_first_flight"; end
    [~, modelName] = fileparts(string(model));
    state = vehicle_state(modelName);
    log.vehicle_name = "";   % name of the vehicle configuration of tools/vehicle_panel.m, empty for the one of config/ (#355)
    if ~isempty(state), log.vehicle_name = string(state.name); end
    log.p_rotor = p.rotor;
    log.motor_tilt_deg = tilt(1, :);
    log.motor_tilt_error_deg = tilt(2, :);
    log.sim_time_s = elapsed;
    flown = struct("p", p, "k", k);
end

function printYawGain(cfg, p, flown, tilt)
    % From the gain in config/, not from the one of cfg.gains, which may be the suggested value already.
    cfg.gains = struct();
    [~, ~, ~, k] = models.firstFlightSetup(cfg);
    factor = alloc.yawGainForTilt(p.alloc);
    fprintf("Motor tilt %s deg: suggested MC_YAWRATE_K = %.4g (%.4g without tilt), this flight uses %.4g.\n", ...
        join(compose("%g", tilt), "/"), factor * k.gains.MC_YAWRATE_K, k.gains.MC_YAWRATE_K, flown);
end
