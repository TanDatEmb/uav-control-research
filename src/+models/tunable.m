function parameter = tunable(value)
%TUNABLE A Simulink.Parameter that stays tunable while DefaultParameterBehavior is Inlined (ADR-0006 D52, issue #98).
%   parameter = models.tunable(value) wraps the struct p, k or ic of models.loopSetup. A new value acts without a build as long
%   as the field names, types and sizes stay the same; under Fast Restart that holds for k and ic, p stays as compiled.
%   Code generation allows no NaN or Inf in a tunable structure. p has two (config/env/environment_params.m): the speed at 20 ft NaN
%   (take the mean wind) and the endless gust Inf. In the model both are realmax: env.drydenStep reads it as NaN, and no vehicle
%   flies to the end of such a gust. tools/model_p.m gives NaN and Inf back.
    if isstruct(value) && isfield(value, "environment")
        if isnan(value.environment.wind_speed_20ft_m_s), value.environment.wind_speed_20ft_m_s = realmax; end
        if value.environment.gust_hold_m == Inf, value.environment.gust_hold_m = realmax; end
    end
    parameter = Simulink.Parameter(value);
    parameter.CoderInfo.StorageClass = "SimulinkGlobal";   % shown as "Model default"; "Auto" is inlined in generated code
end
