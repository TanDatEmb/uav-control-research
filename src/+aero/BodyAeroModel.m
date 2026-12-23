classdef BodyAeroModel < Simulink.IntEnumType
    %BODYAEROMODEL Fidelity level of the body aerodynamics (docs/PLANT_ARCHITECTURE.md 11.2).
    %   Held in the non-tunable level.body_aero of config/vehicle/body_aero_params.m, dispatched inside aero.bodyDrag.
    enumeration
        none (0)            % L0 no force
        quadraticDrag (1)   % L1 drag area per body axis (#63)
    end
end
