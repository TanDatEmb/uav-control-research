function parameter = tunable(value)
%TUNABLE A Simulink.Parameter that stays tunable while DefaultParameterBehavior is Inlined (ADR-0006 D52, issue #98).
%   parameter = models.tunable(value) wraps the struct k or ic of models.loopSetup. A new value acts without a recompile, also
%   under Fast Restart, as long as the field names, types and sizes stay the same.
    parameter = Simulink.Parameter(value);
    parameter.CoderInfo.StorageClass = "SimulinkGlobal";   % shown as "Model default"; "Auto" is inlined in generated code
end
