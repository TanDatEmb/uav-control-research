classdef AtmosphereModel < Simulink.IntEnumType
    %ATMOSPHEREMODEL Fidelity level of the atmosphere (ADR-0005 D31, docs/PLANT_ARCHITECTURE.md section 4).
    %   Held in the non-tunable level.atmosphere of config/env/environment_params.m, dispatched inside env.airDensity.
    enumeration
        isaSeaLevel (0)   % L0 constant density
        isaAltitude (1)   % L1 ISA against altitude with a temperature offset (#119)
    end
end
