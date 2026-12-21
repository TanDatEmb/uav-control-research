classdef EscModel < Simulink.IntEnumType
    %ESCMODEL Fidelity level of the rotor group: eSC model (ADR-0005 D31, D38).
    %   Held in the non-tunable p_propulsion.level and dispatched inside propulsion.rotorStep. Only the L0 member
    %   exists; each later member (names reserved in ADR-0005 D38) comes with the issue that implements it.
    enumeration
        passThrough (0)   % L0 pass-through (speed reference = command)
    end
end
