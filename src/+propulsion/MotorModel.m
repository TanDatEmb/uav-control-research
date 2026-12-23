classdef MotorModel < Simulink.IntEnumType
    %MOTORMODEL Fidelity level of the rotor group: motor and shaft model (ADR-0005 D31, D38).
    %   Held in the non-tunable p_propulsion.level and dispatched inside the motor stages and propulsion.rotorStep.
    %   dcMotor goes with propulsion.EscModel.governor, gzLag with passThrough.
    enumeration
        gzLag (0)     % L0 gz first-order speed lag with clamp
        dcMotor (1)   % L1 DC motor: voltage, current, friction and propeller torque on the shaft inertia
    end
end
