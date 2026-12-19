function g = positionParams(p)
%POSITIONPARAMS Validated position controller parameters from the PX4 parameter struct (names verbatim, D27), limited as
%   MulticopterPositionControl::parameters_update does (PX4 v1.18.0): MPC_TILTMAX_AIR at most 89 deg, MPC_TILTMAX_LND at
%   most MPC_TILTMAX_AIR, MPC_LAND_SPEED at most MPC_Z_VEL_MAX_DN, MPC_TKO_SPEED at most MPC_Z_VEL_MAX_UP (used by the
%   takeoff logic, issue #55), MPC_THR_HOVER inside [MPC_THR_MIN, MPC_THR_MAX]. Degrees are converted once (frames.degToRad).
%   MPC_VEL_LP and MPC_ACC_DECOUPLE are held fixed by config/px4/px4_param_manifest.m and may be absent from p (0 and 1);
%   the velocity low-pass is not implemented, so MPC_VEL_LP must be 0.
%   Error id: ctrl:params.
    if ~isstruct(p) || ~isscalar(p)
        error("ctrl:params", "p must be a scalar struct.");
    end
    pos_p = nonNegative([num(p, "MPC_XY_P"); num(p, "MPC_XY_P"); num(p, "MPC_Z_P")]);
    vel_p = nonNegative([num(p, "MPC_XY_VEL_P_ACC"); num(p, "MPC_XY_VEL_P_ACC"); num(p, "MPC_Z_VEL_P_ACC")]);
    vel_i = nonNegative([num(p, "MPC_XY_VEL_I_ACC"); num(p, "MPC_XY_VEL_I_ACC"); num(p, "MPC_Z_VEL_I_ACC")]);
    vel_d = nonNegative([num(p, "MPC_XY_VEL_D_ACC"); num(p, "MPC_XY_VEL_D_ACC"); num(p, "MPC_Z_VEL_D_ACC")]);
    vel_xy_max = nonNegative(num(p, "MPC_XY_VEL_MAX"));
    vel_up_max = nonNegative(num(p, "MPC_Z_VEL_MAX_UP"));
    vel_dn_max = nonNegative(num(p, "MPC_Z_VEL_MAX_DN"));
    airDeg = pxMin(nonNegative(num(p, "MPC_TILTMAX_AIR")), 89);
    lndDeg = pxMin(nonNegative(num(p, "MPC_TILTMAX_LND")), airDeg);
    thr_min = nonNegative(num(p, "MPC_THR_MIN"));
    thr_max = num(p, "MPC_THR_MAX");
    xy_margin = nonNegative(num(p, "MPC_THR_XY_MARG"));
    if thr_max < thr_min || thr_max < xy_margin
        error("ctrl:params", "MPC_THR_MAX must be at least MPC_THR_MIN and MPC_THR_XY_MARG.");
    end
    landSpeed = num(p, "MPC_LAND_SPEED");
    cutoff = num(p, "MPC_VELD_LP");
    if ~(vel_p(1) > 0) || ~(vel_xy_max > 0) || ~(landSpeed > 0) || ~(cutoff > 0)
        error("ctrl:params", "MPC_XY_VEL_P_ACC, MPC_XY_VEL_MAX, MPC_LAND_SPEED and MPC_VELD_LP must be > 0.");
    end
    if isfield(p, "MPC_VEL_LP")
        if num(p, "MPC_VEL_LP") ~= 0
            error("ctrl:params", "MPC_VEL_LP is not implemented and must be 0.");
        end
    end
    decouple = 1;
    if isfield(p, "MPC_ACC_DECOUPLE")
        decouple = num(p, "MPC_ACC_DECOUPLE");
    end
    if decouple ~= 0 && decouple ~= 1
        error("ctrl:params", "MPC_ACC_DECOUPLE must be 0 or 1.");
    end
    g = struct("pos_p", pos_p, "vel_p", vel_p, "vel_i", vel_i, "vel_d", vel_d, "vel_xy_max", vel_xy_max, ...
        "vel_up_max", vel_up_max, "vel_dn_max", vel_dn_max, "tilt_air", frames.degToRad(airDeg), ...
        "tilt_lnd", frames.degToRad(lndDeg), "thr_min", thr_min, "thr_max", thr_max, "xy_margin", xy_margin, ...
        "thr_hover", pxConstrain(num(p, "MPC_THR_HOVER"), thr_min, thr_max), "land_speed", pxMin(landSpeed, vel_dn_max), ...
        "tko_speed", pxMin(nonNegative(num(p, "MPC_TKO_SPEED")), vel_up_max), "veld_tau", 1 / (2 * pi * cutoff), ...
        "decouple", decouple == 1);
end

function x = num(p, name)
    if ~isfield(p, name)
        error("ctrl:params", "p lacks %s.", name);
    end
    x = p.(name);
    if ~isa(x, "double") || ~isscalar(x) || ~isreal(x) || ~isfinite(x)
        error("ctrl:params", "%s must be a finite real double scalar.", name);
    end
end

function x = nonNegative(x)
    if any(x < 0)
        error("ctrl:params", "Gains and limits must be >= 0.");
    end
end
