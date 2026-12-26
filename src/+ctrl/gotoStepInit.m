function s = gotoStepInit()
%GOTOSTEPINIT Initial state of ctrl.gotoStep: active (false: the next step starts at the vehicle), position (3 axes) and
%   heading (1 axis, its velocity is the heading and its acceleration the heading rate) trajectories.
    s = struct("active", false, "position", jerkTrajectoryInit(3), "heading", jerkTrajectoryInit(1));
end
