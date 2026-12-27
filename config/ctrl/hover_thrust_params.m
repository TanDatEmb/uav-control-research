function entries = hover_thrust_params()
%HOVER_THRUST_PARAMS Hover thrust estimator (one dictionary entry, issue #58).
%   PX4 v1.18.0 (935addf1) defaults, names and units of mc_hover_thrust_estimator/hover_thrust_estimator_params.yaml. The
%   filter starts at MPC_THR_HOVER of the profile. PX4 always runs the estimator; here it is off unless the level says so.
    entries.hover_thrust_params = struct( ...
        "level", struct("hover_thrust", ctrl.HoverThrustModel.parameter), ...
        "HTE_HT_NOISE", 0.0036, ...   % normalised thrust per s, process noise
        "HTE_ACC_GATE", 3, ...        % standard deviations, gate of the acceleration innovation
        "HTE_HT_ERR_INIT", 0.1, ...   % normalised thrust, 1-sigma at the start
        "HTE_VXY_THR", 10, ...        % m/s, above it the measurement noise grows with the horizontal speed
        "HTE_VZ_THR", 2, ...          % m/s, the same for the vertical speed
        "HTE_THR_RANGE", 0.2);        % normalised thrust, largest distance from MPC_THR_HOVER
end
