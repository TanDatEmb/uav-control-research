function p = model_p(m)
%MODEL_P The parameters p of the open model m as a struct (issue #354).
%   In the model workspace p is a Simulink.Parameter (models.tunable), so that a new value needs no build.
%   The realmax that models.tunable puts in place of NaN and Inf is taken back.
    p = getVariable(get_param(m, "ModelWorkspace"), "p");
    if isa(p, "Simulink.Parameter")
        p = p.Value;
        if p.environment.wind_speed_20ft_m_s == realmax, p.environment.wind_speed_20ft_m_s = NaN; end
        if p.environment.gust_hold_m == realmax, p.environment.gust_hold_m = Inf; end
    end
end
