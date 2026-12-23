classdef RotorBodyModel < Simulink.IntEnumType
    %ROTORBODYMODEL Fidelity level of the rotor group: effect of the rotor on the body (ADR-0005 D31, D38).
    %   Held in the non-tunable p_propulsion.level and dispatched inside propulsion.hubWrench. The numbers
    %   are the values of the model selector variant_rotor_body.
    enumeration
        reactionOnly (0)   % L0 reaction torque only
        momentum (1)       % L1 also the reaction of a changing rotor speed and the gyroscopic moment (#87)
    end
end
