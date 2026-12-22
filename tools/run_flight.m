function log = run_flight(cfg, model)
%RUN_FLIGHT Run models/uav_first_flight.slx for a run_loop cfg and return its logs (issue #56).
%   log = run_flight(cfg) takes the cfg of tools/run_loop.m (profile inside cfg); the model wires the flight-sequence
%   loop, so cfg needs flight_sequence (and with it position_control and attitude_control). p and ic come from
%   models.firstFlightSetup(cfg) and override the model workspace through Simulink.SimulationInput.setVariable, so
%   the model file never turns dirty. log = run_flight(cfg, model) runs another build of the model (a loaded model
%   name or an .slx file; tests build into a temporary folder).
%   log fields:
%     signals   struct, one timetable per logged signal of the model (bus elements as variables, time in s);
%     time_s, state, motor_cmd_rad_s, rotor_speed_rad_s: as in run_loop, at 4 kHz from t = 0; rotor_speed_rad_s is
%               taken one step later than the rotor block output, as run_loop logs it before the G0 step.
%     sim_time_s  wall-clock time of sim, s.
%   Error id: run_flight:config.
    if nargin < 2
        model = fullfile(fileparts(fileparts(mfilename("fullpath"))), "models", "uav_first_flight.slx");
    end
    [p, ic, cfg] = models.firstFlightSetup(cfg);
    if isempty(cfg.flight_sequence)
        error("run_flight:config", "the first-flight model needs cfg.flight_sequence.");
    end
    if ~isempty(cfg.external_wrench_events)
        error("run_flight:config", "the model has no external_wrench_events; use run_loop.");
    end
    [folder, name] = fileparts(string(model));
    if bdIsLoaded(name) && folder ~= ""
        loaded = string(get_param(name, "FileName"));
        info = dir(model);
        if isempty(info) || loaded ~= string(fullfile(info(1).folder, info(1).name))
            error("run_flight:loaded", "%s is loaded from %s, not from %s; close it first.", name, loaded, model);
        end
    elseif ~bdIsLoaded(name)
        load_system(model);   % a file path loads without a path change
    end
    in = Simulink.SimulationInput(name);
    in = in.setVariable("p", p, "Workspace", name);
    in = in.setVariable("ic", ic, "Workspace", name);
    in = in.setModelParameter("StopTime", sprintf("%.17g", p.n_steps * p.dt0));
    clock = tic;
    out = sim(in);
    log.sim_time_s = toc(clock);
    if ~isempty(out.ErrorMessage)
        error("run_flight:sim", "%s", out.ErrorMessage);
    end

    log.signals = struct();
    logsout = out.logsout;
    for k = 1:logsout.numElements
        element = logsout.getElement(k);
        log.signals.(element.Name) = toTimetable(element.Values);
    end
    n = p.n_steps + 1;
    state = log.signals.state;
    log.time_s = seconds(state.Time);
    log.state = state.Data;
    applied = log.signals.actuator_outputs_applied;
    log.motor_cmd_rad_s = applied.output(:, 1:p.n_rotor);
    speed = log.signals.rotor_telemetry.rotor_speed_rad_s(:, 1:p.n_rotor);
    log.rotor_speed_rad_s = [ic.rotor_telemetry.rotor_speed_rad_s(1:p.n_rotor)'; speed(1:n - 1, :)];
end

function tt = toTimetable(values)
    % A timeseries, or a struct of timeseries for a bus: one variable per element, one row per sample.
    if isstruct(values)
        names = fieldnames(values);
        first = values.(names{1});
        tt = timetable(seconds(first.Time));
        for k = 1:numel(names)
            tt.(names{k}) = rows(values.(names{k}));
        end
    else
        tt = timetable(seconds(values.Time), rows(values), 'VariableNames', {'Data'});
    end
end

function d = rows(ts)
    % Samples along the first dimension, whatever the signal's dimensions.
    d = ts.Data;
    n = numel(ts.Time);
    if ~ts.IsTimeFirst   % time along the last dimension: move it to the first
        d = permute(d, [ndims(d), 1:ndims(d) - 1]);
    end
    d = reshape(d, n, []);
end
