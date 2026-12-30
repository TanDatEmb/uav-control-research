function parameter = tunable(value)
%TUNABLE A Simulink.Parameter that stays tunable while DefaultParameterBehavior is Inlined (ADR-0006 D52, issue #98).
%   parameter = models.tunable(value) wraps the struct p, k or ic of models.loopSetup. A new value acts without a build as long
%   as the field names, types and sizes stay the same; under Fast Restart that holds for k and ic, p stays as compiled.
%   Code generation allows no NaN or Inf in a tunable structure. p has two (config/env/environment_params.m), which get the finite
%   value that flies the same bits: the speed at 20 ft NaN becomes the horizontal speed of the mean wind, as in env.drydenStep, and
%   the endless gust 1e9 m long. Compare a p with the one of the model as models.tunable(p).Value.
    if isstruct(value) && isfield(value, "environment"), value.environment = finiteWind(value.environment); end
    parameter = Simulink.Parameter(value);
    parameter.CoderInfo.StorageClass = "SimulinkGlobal";   % shown as "Model default"; "Auto" is inlined in generated code
end

function environment = finiteWind(environment)
    wind = environment.wind_ned_m_s;
    if isnan(environment.wind_speed_20ft_m_s), environment.wind_speed_20ft_m_s = sqrt(wind(1)^2 + wind(2)^2); end
    if isinf(environment.gust_hold_m), environment.gust_hold_m = 1e9; end
end
