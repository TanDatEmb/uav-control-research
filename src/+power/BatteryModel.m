classdef BatteryModel < Simulink.IntEnumType
    %BATTERYMODEL Fidelity level of the battery (ADR-0005 D31, docs/PLANT_ARCHITECTURE.md 10.1).
    %   Held in the non-tunable level.battery of config/power/battery_params.m, dispatched inside power.batteryStep.
    enumeration
        idealSource (0)   % L0 constant bus voltage
        rint (1)          % L1 open-circuit voltage and ohmic resistance (#61)
        thevenin (2)      % L2 L1 plus one polarization RC pair (#61)
    end
end
