function [in, p, ic] = flight_input(cfg, model)
%FLIGHT_INPUT Load models/uav_first_flight.slx and return its Simulink.SimulationInput for a run_loop cfg (issues #56, #99).
%   [in, p, ic] = flight_input(cfg[, model]) as described in tools/run_flight.m, which runs the input with sim; also
%   tools/run_campaign.m, which runs several with parsim. p and ic are needed by tools/flight_log.m.
%   Error ids: run_flight:config, run_flight:loaded.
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
end
