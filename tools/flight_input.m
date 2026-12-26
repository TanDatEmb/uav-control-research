function [in, p, ic, k] = flight_input(cfg, model)
%FLIGHT_INPUT Load models/uav_first_flight.slx and return its Simulink.SimulationInput for a run_loop cfg (issues #56, #99).
%   [in, p, ic, k] = flight_input(cfg[, model]) as described in tools/run_flight.m, which runs the input with tools/sim_flight.m; also
%   tools/run_campaign.m, which runs several with parsim. p and ic are needed by tools/flight_log.m.
%   Under Fast Restart k and ic act, p does not (ADR-0006 D52): put p into the model workspace before switching it on. Then
%   in leaves p out, and a cfg with another p (the duration may differ) is an error. Do not run an in made before the switch:
%   it carries its own p, and later calls would compare with the wrong one.
%   Error ids: run_flight:config (rate control only, or an attitude step between two 50 Hz ticks), run_flight:loaded,
%   run_flight:structure (another p, or another number of mission segments, under Fast Restart).
    if nargin < 2
        model = fullfile(fileparts(fileparts(mfilename("fullpath"))), "models", "uav_first_flight.slx");
    end
    [p, ic, cfg, k] = models.firstFlightSetup(cfg);
    if ~cfg.attitude_control
        error("run_flight:config", "the first-flight model needs cfg.attitude_control.");
    end
    ticks = cfg.attitude_sp_times_s / p.dt3;
    if ~p.position_loop && any(abs(ticks - round(ticks)) > 1e-6)
        error("run_flight:config", "attitude_sp_times_s must be multiples of 20 ms: the model reads them at 50 Hz.");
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
    if string(get_param(name, "FastRestart")) == "off"
        % p is inlined, so another value compiles the model again (over a minute). Only StopTime reads p.n_steps, and it is
        % set below: the model keeps its own n_steps (issue #197). The p returned here has the n_steps of the cfg.
        inlined = p;
        inlined.n_steps = getVariable(get_param(name, "ModelWorkspace"), "p").n_steps;
        in = in.setVariable("p", inlined, "Workspace", name);
    elseif ~isequaln(rmfield(p, "n_steps"), rmfield(getVariable(get_param(name, "ModelWorkspace"), "p"), "n_steps"))
        error("run_flight:structure", "p differs from the one the model was compiled with: switch Fast Restart off first.");
    elseif segments(k) ~= segments(getVariable(get_param(name, "ModelWorkspace"), "k").Value)
        error("run_flight:structure", "another number of mission segments than the model was compiled with: switch Fast Restart off first.");
    end
    in = in.setVariable("ic", models.tunableIc(ic), "Workspace", name);
    in = in.setVariable("k", models.tunable(k), "Workspace", name);
    % One source for the level (ADR-0006 D77 rule 5): each selector takes the level in p that run_loop dispatches.
    % Changing only a selector under Fast Restart keeps ic, whose first wrench is that of the old level.
    % Every level is compiled, so p needs valid values for the inactive levels too (e.g. both atmosphere levels).
    levels = unique([models.firstFlightSchedule().level]);   % the two motor rows share one selector
    for level = levels(levels ~= "")
        at = cellstr(split(level, "."));
        in = in.setVariable("variant_" + at{end}, Simulink.Parameter(getfield(p, at{:})));
    end
    in = in.setModelParameter("StopTime", sprintf("%.17g", p.n_steps * p.dt0));
end

function n = segments(k)
    % 0 without a mission: the sizes in k cannot change under Fast Restart.
    n = 0;
    if isfield(k, "flight_sequence") && isfield(k.flight_sequence, "start_s"), n = numel(k.flight_sequence.start_s); end
end
