function parameter = tunable(value)
%TUNABLE A Simulink.Parameter that stays tunable while DefaultParameterBehavior is Inlined (ADR-0006 D52, issue #98).
%   parameter = models.tunable(value) wraps the struct p, k or ic of models.loopSetup. A new value acts without a build as long
%   as the field names, types and sizes stay the same; under Fast Restart that holds for k and ic, p stays as compiled.
    parameter = Simulink.Parameter(value);
    parameter.CoderInfo.StorageClass = "SimulinkGlobal";   % shown as "Model default"; "Auto" is inlined in generated code
end
