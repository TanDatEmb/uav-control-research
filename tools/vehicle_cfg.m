function cfg = vehicle_cfg(cfg, state)
%VEHICLE_CFG Put a vehicle configuration of tools/vehicle_panel.m into a run_loop cfg (issue #355).
%   cfg = vehicle_cfg(cfg, state): state from tools/vehicle_state.m; [] leaves cfg as it is. Fields set: cfg.vehicle (mass, inertia,
%   motor lags, ESC current limit, battery capacity, arm length, thrust constant), cfg.command_delay_s, cfg.motor_tilt_deg and, on request, in cfg.gains the
%   hover thrust (state.follow) and MC_YAWRATE_K for the tilt (state.apply_yaw: the default gain times the factor, a tuned
%   value of that gain is replaced). Nothing is read from config/ files that is typed here.
%   Needs src and config/ on the path or the project open (tools/vehicle_description.m).
    if isempty(state), return, end
    originalPath = path;
    restorePath = onCleanup(@() path(originalPath));
    root = string(fileparts(fileparts(mfilename("fullpath"))));
    addpath(fullfile(root, "src"), genpath(fullfile(root, "config")));
    d = vehicle_description();
    v = state.values;
    out = vehicle_derived(d, v);
    if ~isempty(out.problems), error("vehicle_cfg:invalid", "%s", join(out.problems, " ")); end
    if isfield(cfg, "levels") && isfield(cfg.levels, "motor") && cfg.levels.motor == propulsion.MotorModel.dcMotor ...
            && v.lag_up_s > vehicle_lag_limit(v) * (1 + 1e-9)
        error("vehicle_cfg:lagL1", "At motor level L1 the lag cannot be slower than %.3g s, the open-loop time constant of the motor; " + ...
            "the lag you entered is not reached there. Use a faster lag or motor level L0.", vehicle_lag_limit(v));
    end
    cfg.vehicle = struct("mass_kg", v.mass_kg, "inertia_diag_kg_m2", [v.inertia_xx_kg_m2; v.inertia_yy_kg_m2; v.inertia_zz_kg_m2], ...
        "time_constant_up_s", v.lag_up_s, "time_constant_down_s", v.lag_down_s, "esc_current_max_a", v.esc_current_max_a, ...
        "battery_capacity_ah", v.battery_capacity_ah, "arm_length_m", v.arm_length_m, "motor_thrust_coeff_n_s2", v.thrust_coeff_n_s2);
    cfg.command_delay_s = v.command_delay_s;
    cfg.motor_tilt_deg = v.tilt_deg;
    if ~isfield(cfg, "gains"), cfg.gains = struct(); end
    if state.follow, cfg.gains.MPC_THR_HOVER = out.hover_thrust; end
    if state.apply_yaw
        base = px4_default_gains().px4_default_gains.MC_YAWRATE_K;   % always the default: applying twice must not scale twice
        cfg.gains.MC_YAWRATE_K = base * out.yaw_gain_factor;
    end
end
