function p = model_p(m)
%MODEL_P The structural parameters p of the open model m as a struct (issue #354).
%   In the model workspace p is a Simulink.Parameter (models.tunable), so that a new value needs no build.
    p = getVariable(get_param(m, "ModelWorkspace"), "p");
    if isa(p, "Simulink.Parameter"), p = p.Value; end
end
