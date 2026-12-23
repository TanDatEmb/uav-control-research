classdef EscModel < Simulink.IntEnumType
    %ESCMODEL Fidelity level of the rotor group: ESC model (ADR-0005 D31, D38).
    %   Held in the non-tunable p_propulsion.level and dispatched inside propulsion.escStep and propulsion.rotorStep.
    %   governor goes with propulsion.MotorModel.dcMotor, passThrough with gzLag. dutyMap (name reserved in ADR-0005
    %   D38) comes with the issue that implements it.
    enumeration
        passThrough (0)   % L0 pass-through (speed reference = command)
        governor (1)      % L1 closed-loop speed governor with current limits (propulsion.escGovernorStep)
    end
end
