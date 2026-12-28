function s = hoverThrustEstimatorStepInit(p_hover_thrust, on_ground)
%HOVERTHRUSTESTIMATORSTEPINIT Start of block hover_thrust_estimator, from p alone: the same for every flight.
%   on_ground false: the run starts in the air. The first tick puts the tunable MPC_THR_HOVER into the filter (hover is NaN until then).
    s = ctrl.hoverThrustEstimatorInit(struct("MPC_THR_HOVER", 0.5), p_hover_thrust, ~on_ground);
    s.hover = NaN;
end
