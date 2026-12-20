function s = positionControlInit(p, in_air)
%POSITIONCONTROLINIT Initial state of ctrl.positionControl.
%   s = ctrl.positionControlInit(p, in_air) with p the parameter struct of ctrl.positionControl and in_air logical: true
%   starts the tilt limit at MPC_TILTMAX_AIR (start in flight), false at 0 (PX4 start on the ground, slewed up on takeoff).
%   State (fixed fields, no persistent variable, spec D8): vel_int (3x1, m/s^2), hover (normalised hover thrust,
%   MPC_THR_HOVER limited to [0.1, 0.9]), acc_sp_prev (3x1, m/s^2, last acceleration setpoint), vel_prev and vel_deriv
%   (3x1, velocity derivative filter), tilt_limit (rad).
%   Error ids: ctrl:params, ctrl:input.
    g = positionParams(p);
    if ~islogical(in_air) || ~isscalar(in_air)
        error("ctrl:input", "in_air must be a logical scalar.");
    end
    tilt = 0;
    if in_air
        tilt = g.tilt_air;
    end
    s = struct("vel_int", zeros(3, 1), "hover", pxConstrain(g.thr_hover, 0.1, 0.9), "acc_sp_prev", zeros(3, 1), ...
        "vel_prev", zeros(3, 1), "vel_deriv", zeros(3, 1), "tilt_limit", tilt);
end
