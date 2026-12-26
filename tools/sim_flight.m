function out = sim_flight(in)
%SIM_FLIGHT Run one input of tools/flight_input.m with sim and leave the open model as it was (issue #98).
%   k of the input goes into the model workspace for the run, not through setVariable: with Fast Restart off, setVariable cuts
%   the Dashboard sliders off k, and they move without effect until the next compile (measured in R2025b). After the run, also
%   after a failed one, the workspace has its own k again, moved sliders included, and the model is not marked as changed by it.
%   A cfg without waypoints has no element for the two offset sliders; the warning about that is off during the run only.
    name = in.ModelName;
    workspace = get_param(name, "ModelWorkspace");
    k = models.tunable(getVariable(workspace, "k").Value);   % made anew: a copy of a parameter may lose its storage class
    dirty = get_param(name, "Dirty");
    at = string({in.Variables.Name}) == "k";
    during = models.tunable(in.Variables(at).Value.Value);   % not the object of in, which a slider could change
    in.Variables(at) = [];
    previous = warning("off", "SimulinkHMI:errors:NonExistantBoundVariable");
    back = onCleanup(@() restore(name, workspace, k, dirty, previous));
    assignin(workspace, "k", during);
    try
        out = sim(in);
    catch cause
        clear back   % the model has its k again
        bindAgain(name, dirty);
        rethrow(cause);
    end
end

function restore(name, workspace, k, dirty, previous)
    back = onCleanup(@() warning(previous));   % last, also when a line below fails
    clean = onCleanup(@() set_param(name, "Dirty", dirty)); %#ok<NASGU>
    assignin(workspace, "k", k);
    bind_sliders(name);   % the flight of the input may have had other sliders than the open model
end

function bindAgain(name, dirty)
    % A run that failed before it compiled leaves each slider with one working move. A model that cannot compile stays as it is.
    previous = warning("off", "SimulinkHMI:errors:NonExistantBoundVariable");
    back = onCleanup(@() warning(previous));
    try
        if string(get_param(name, "FastRestart")) == "off"
            set_param(name, "SimulationCommand", "update");
            set_param(name, "Dirty", dirty);
        end
    catch
    end
end
