classdef HoverThrustModel < Simulink.IntEnumType
    %HOVERTHRUSTMODEL Source of the hover thrust in position control (issue #58, ADR-0005 D31), dispatched in ctrl.hoverThrustEstimator.
    enumeration
        parameter (0)   % MPC_THR_HOVER; the estimate stays zero and not valid
        estimator (1)   % one-state Kalman filter, as PX4 mc_hover_thrust_estimator
    end
end
