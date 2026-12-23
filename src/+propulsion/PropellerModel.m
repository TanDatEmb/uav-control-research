classdef PropellerModel < Simulink.IntEnumType
    %PROPELLERMODEL Fidelity level of the rotor group: propeller aerodynamic model (ADR-0005 D31, D38).
    %   Held in the non-tunable p_propulsion.level and dispatched inside propulsion.rotorStep. Each later
    %   member (names reserved in ADR-0005 D38) comes with the issue that implements it.
    enumeration
        gzHover (0)   % L0 gz hover (T = k F w^2, Q = k Q w^2, no drag)
        gzFull (1)    % L1 gz full parity: L0 plus rotor drag and rolling moment (#59)
        bemt (2)      % L2 blade element momentum: thrust and torque from inflow and density, drag of gzFull (#60)
        advanceRatioTable (3)   % C_T(J), C_P(J) from tables, drag and rolling moment as bemt (#155)
    end
end
