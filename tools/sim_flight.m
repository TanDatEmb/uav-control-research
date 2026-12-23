function out = sim_flight(in)
%SIM_FLIGHT Run one input of tools/flight_input.m with sim and leave the open model as it was (issue #98).
%   k of the input goes into the model workspace for the run, not through setVariable: with Fast Restart off, setVariable cuts
%   the Dashboard sliders off k, and they move without effect until the next compile (measured in R2025b). After the run, also
%   after a failed one, the workspace has its own k again, moved sliders included, and the model is not marked as changed by it.
    name = in.ModelName;
    workspace = get_param(name, "ModelWorkspace");
    k = models.tunable(getVariable(workspace, "k").Value);   % made anew: a copy of a parameter may lose its storage class
    dirty = get_param(name, "Dirty");
    back = onCleanup(@() restore(name, workspace, k, dirty));
    at = string({in.Variables.Name}) == "k";
    assignin(workspace, "k", in.Variables(at).Value);
    in.Variables(at) = [];
    out = sim(in);
end

function restore(name, workspace, k, dirty)
    assignin(workspace, "k", k);
    set_param(name, "Dirty", dirty);
end
