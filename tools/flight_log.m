function log = flight_log(out, p, ic)
%FLIGHT_LOG The run_flight log of a Simulink.SimulationOutput (fields: tools/run_flight.m, without the
%   ones that it adds from the clock and cfg: sim_time_s, p_rotor, motor_tilt_deg, motor_tilt_error_deg).
%   p and ic come from the flight_input call of the run. Error id: run_flight:sim (the simulation failed).
    if ~isempty(out.ErrorMessage)
        error("run_flight:sim", "%s", out.ErrorMessage);
    end
    log = struct();
    log.signals = struct();
    logsout = out.logsout;
    for k = 1:logsout.numElements
        element = logsout.getElement(k);
        log.signals.(element.Name) = toTimetable(element.Values);
    end
    n = p.n_steps + 1;
    state = log.signals.x_k;
    log.time_s = seconds(state.Time);
    log.state = state.Data;
    applied = log.signals.actuator_outputs_prev_g0;
    log.motor_cmd_rad_s = applied.output(:, 1:p.n_rotor);
    speed = log.signals.rotor_telemetry.rotor_speed_rad_s(:, 1:p.n_rotor);
    log.rotor_speed_rad_s = [ic.rotor_telemetry.rotor_speed_rad_s(1:p.n_rotor)'; speed(1:n - 1, :)];
end

function tt = toTimetable(values)
    % A timeseries, or a struct of timeseries for a bus: one variable per element, one row per sample. An array of buses in a
    % bus (esc of EscStatus) gives one column per element of the array and field: esc.esc_rpm(:, 2). Its fields are scalars.
    if isstruct(values)
        names = fieldnames(values);
        first = values.(names{1});
        tt = timetable(seconds(first.Time));
        for k = 1:numel(names)
            if isstruct(values.(names{k}))
                tt.(names{k}) = inner(values.(names{k}));
            else
                tt.(names{k}) = rows(values.(names{k}));
            end
        end
    else
        tt = timetable(seconds(values.Time), rows(values), 'VariableNames', {'Data'});
    end
end

function t = inner(values)
    t = table();
    for name = string(fieldnames(values))'
        columns = arrayfun(@(v) rows(v.(name)), values(:)', "UniformOutput", false);
        t.(name) = [columns{:}];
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
