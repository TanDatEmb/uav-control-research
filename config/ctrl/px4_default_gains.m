function entries = px4_default_gains()
%PX4_DEFAULT_GAINS PX4 multicopter default controller parameters as published (one dictionary entry).
%   Field names, values and units exactly as in the PX4-Autopilot parameter files (BSD-3-Clause), upper case as in
%   PX4 (D27). Not converted to SI here: PX4 rate gains act on a normalised torque, and the conversion is done at the
%   point of use through src/+frames (rule 8). Parameters that depend on the profile (CA_ROTORn_PX/PY/KM, THR_MDL_FAC,
%   MPC_THR_HOVER) are in config/profiles/; the held-fixed ones are in config/px4/px4_param_manifest.m.
%   Sources, PX4-Autopilot tag v1.18.0 (935addf1), re-read for every value:
%     src/modules/mc_rate_control/mc_rate_control_params.yaml: rate P, I, D, FF, K, limits and MC_YAW_TQ_CUTOFF (Hz).
%     src/modules/mc_att_control/mc_att_control_params.yaml: attitude P in 1/s, yaw weight, rate limits in deg/s,
%       reference model MC_REF_W_N (rad/s), MC_REF_FF, MC_REF_FF_MAX (deg/s).
%     src/modules/mc_pos_control/multicopter_position_control_gain_params.yaml and ..._limits_params.yaml,
%       ..._position_control_params.yaml (MPC_THR_XY_MARG, MPC_VELD_LP), ..._takeoff_land_params.yaml (MPC_TKO_*,
%       MPC_LAND_SPEED): gains per second, speeds in m/s, tilt in deg, thrust normalised 0..1.
%     src/modules/mc_pos_control/multicopter_autonomous_params.yaml and multicopter_altitude_mode_params.yaml: limits of
%       the goto smoother (ctrl.gotoStep, shaped mission segments only).
%     src/modules/land_detector/land_detector_params_mc.yaml: LNDMC_*; src/modules/commander/commander_params.yaml:
%       COM_SPOOLUP_TIME, COM_DISARM_LAND (s); src/modules/sensors/vehicle_angular_velocity/imu_gyro_parameters.yaml:
%       gyro and D-term low-pass cut-offs in Hz.
%   MPC_LAND_SPEED is the PX4 default 0.7 m/s, also used by the first-flight scenario (Owner decision B-3 on #55).
    g = struct( ...
        "MC_ROLLRATE_P", 0.15, "MC_ROLLRATE_I", 0.2, "MC_ROLLRATE_D", 0.003, "MC_ROLLRATE_FF", 0, "MC_ROLLRATE_K", 1, "MC_RR_INT_LIM", 0.3, ...
        "MC_PITCHRATE_P", 0.15, "MC_PITCHRATE_I", 0.2, "MC_PITCHRATE_D", 0.003, "MC_PITCHRATE_FF", 0, "MC_PITCHRATE_K", 1, "MC_PR_INT_LIM", 0.3, ...
        "MC_YAWRATE_P", 0.2, "MC_YAWRATE_I", 0.1, "MC_YAWRATE_D", 0, "MC_YAWRATE_FF", 0, "MC_YAWRATE_K", 1, "MC_YR_INT_LIM", 0.3, ...
        "MC_YAW_TQ_CUTOFF", 2, ...                                                                    % Hz
        "MC_ROLL_P", 4, "MC_PITCH_P", 4, "MC_YAW_P", 2.8, "MC_YAW_WEIGHT", 0.4, ...                   % 1/s, -
        "MC_ROLLRATE_MAX", 220, "MC_PITCHRATE_MAX", 220, "MC_YAWRATE_MAX", 200, ...                   % deg/s
        "MC_REF_W_N", 50, "MC_REF_FF", 0, "MC_REF_FF_MAX", 100, ...                                   % rad/s, -, deg/s
        "MPC_XY_P", 0.95, "MPC_Z_P", 1, ...                                                           % 1/s
        "MPC_XY_VEL_P_ACC", 1.8, "MPC_XY_VEL_I_ACC", 0.4, "MPC_XY_VEL_D_ACC", 0.2, ...                % m/s^2 per m/s, per m (I), per m/s^2 (D)
        "MPC_Z_VEL_P_ACC", 4, "MPC_Z_VEL_I_ACC", 2, "MPC_Z_VEL_D_ACC", 0, ...
        "MPC_XY_VEL_MAX", 12, "MPC_Z_VEL_MAX_UP", 3, "MPC_Z_VEL_MAX_DN", 1.5, ...                     % m/s
        "MPC_TILTMAX_AIR", 45, "MPC_TILTMAX_LND", 12, "MPC_THR_MIN", 0.12, "MPC_THR_MAX", 1, ...      % deg, deg, -, -
        "MPC_THR_XY_MARG", 0.3, "MPC_VELD_LP", 5, ...                                                 % -, Hz
        "MPC_TKO_RAMP_T", 3, "MPC_TKO_SPEED", 1.5, "MPC_LAND_SPEED", 0.7, ...                         % s, m/s, m/s
        "LNDMC_Z_VEL_MAX", 0.25, "LNDMC_XY_VEL_MAX", 1.5, "LNDMC_ROT_MAX", 20, ...                    % m/s, m/s, deg/s
        "MPC_XY_CRUISE", 5, "MPC_Z_V_AUTO_UP", 3, "MPC_Z_V_AUTO_DN", 1.5, "MPC_XY_ERR_MAX", 2, ...     % m/s, m/s, m/s, m (goto)
        "MPC_ACC_HOR", 3, "MPC_ACC_UP_MAX", 4, "MPC_ACC_DOWN_MAX", 3, "MPC_JERK_AUTO", 4, ...         % m/s^2 (3x), m/s^3
        "MPC_YAWRAUTO_MAX", 60, "MPC_YAWRAUTO_ACC", 20, ...                                           % deg/s, deg/s^2
        "COM_SPOOLUP_TIME", 1, "COM_DISARM_LAND", 2, ...                                              % s, s
        "IMU_GYRO_CUTOFF", 40, "IMU_DGYRO_CUTOFF", 20);                                               % Hz, Hz
    entries.px4_default_gains = g;
end
