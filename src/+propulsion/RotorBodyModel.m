classdef RotorBodyModel < Simulink.IntEnumType
    %ROTORBODYMODEL Fidelity level of the rotor group: effect of the rotor on the body (ADR-0005 D31, D38).
    %   Held in the non-tunable p_propulsion.level and dispatched inside propulsion.rotorStep. Only the L0 member
    %   exists; each later member (names reserved in ADR-0005 D38) comes with the issue that implements it.
    enumeration
        reactionOnly (0)   % L0 reaction torque only
    end
end
