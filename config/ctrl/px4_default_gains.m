function entries = px4_default_gains()
%PX4_DEFAULT_GAINS PX4 multicopter default controller parameters as published (one dictionary entry).
%   Values and units exactly as in the PX4-Autopilot parameter files (BSD-3-Clause), field name = parameter name in
%   lower case. Not converted to SI here: PX4 rate gains act on a normalised torque, and the conversion to N m is
%   defined together with the allocator normalisation (ADR-0002 D20), where the gains are used.
%   Sources, PX4-Autopilot commit 35836139 (blob):
%     src/modules/mc_rate_control/mc_rate_control_params.yaml (blob d6394e50): rate P, I, D, FF, K and integrator limits;
%       rate gains are per rad/s of rate error (normalised torque, dimensionless).
%     src/modules/mc_att_control/mc_att_control_params.yaml (e9e43018): attitude P in 1/s, yaw weight, rate limits in deg/s.
%     src/modules/mc_pos_control/multicopter_position_control_gain_params.yaml (ec757671): position P in 1/s, velocity
%       gains as acceleration per velocity error.
%     src/modules/mc_pos_control/multicopter_position_control_limits_params.yaml (6593e28f): speeds in m/s, tilt in deg,
%       thrust limits normalised 0..1.
%     src/modules/sensors/vehicle_angular_velocity/imu_gyro_parameters.yaml: gyro and D-term low-pass cut-offs in Hz.
%     ROMFS/px4fmu_common/init.d-posix/airframes/4001_gz_x500 (dae7ea21): CA_ROTOR0..3_KM = +-0.05, the PX4 yaw moment
%       ratio (magnitude only here; spin signs are rigid_body_params.motor_spin_dir). Note it is 3.1 times the Gazebo
%       momentConstant 0.016 that the plant uses (rigid_body_params.yaw_torque_per_thrust_m): an upstream difference.
%   Units are PX4's (deg, deg/s, Hz, 1/s); consumers convert at the point of use through src/+frames (rule 8).
    g = struct( ...
        "mc_rollrate_p", 0.15, "mc_rollrate_i", 0.2, "mc_rollrate_d", 0.003, "mc_rollrate_ff", 0, "mc_rollrate_k", 1, "mc_rr_int_lim", 0.3, ...
        "mc_pitchrate_p", 0.15, "mc_pitchrate_i", 0.2, "mc_pitchrate_d", 0.003, "mc_pitchrate_ff", 0, "mc_pitchrate_k", 1, "mc_pr_int_lim", 0.3, ...
        "mc_yawrate_p", 0.2, "mc_yawrate_i", 0.1, "mc_yawrate_d", 0, "mc_yawrate_ff", 0, "mc_yawrate_k", 1, "mc_yr_int_lim", 0.3, ...
        "mc_roll_p", 4, "mc_pitch_p", 4, "mc_yaw_p", 2.8, "mc_yaw_weight", 0.4, ...                   % 1/s, -
        "mc_rollrate_max", 220, "mc_pitchrate_max", 220, "mc_yawrate_max", 200, ...                   % deg/s
        "mpc_xy_p", 0.95, "mpc_z_p", 1, ...                                                           % 1/s
        "mpc_xy_vel_p_acc", 1.8, "mpc_xy_vel_i_acc", 0.4, "mpc_xy_vel_d_acc", 0.2, ...                % m/s^2 per m/s, per m (I), per m/s^2 (D)
        "mpc_z_vel_p_acc", 4, "mpc_z_vel_i_acc", 2, "mpc_z_vel_d_acc", 0, ...
        "mpc_xy_vel_max", 12, "mpc_z_vel_max_up", 3, "mpc_z_vel_max_dn", 1.5, ...                     % m/s
        "mpc_tiltmax_air", 45, "mpc_tiltmax_lnd", 12, "mpc_thr_min", 0.12, "mpc_thr_max", 1, ...      % deg, deg, -, -
        "imu_gyro_cutoff", 40, "imu_dgyro_cutoff", 20, "ca_rotor_km", 0.05);                         % Hz, Hz, -
    entries.px4_default_gains = g;
end
