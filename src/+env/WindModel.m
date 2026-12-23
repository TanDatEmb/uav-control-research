classdef WindModel < Simulink.IntEnumType
    %WINDMODEL Fidelity level of the wind (docs/PLANT_ARCHITECTURE.md 11.1), dispatched inside plant.windStep.
    enumeration
        steady (0)   % L0 constant wind velocity
        dryden (1)   % L1 constant wind plus Dryden turbulence, MIL-F-8785C low altitude (#63)
    end
end
