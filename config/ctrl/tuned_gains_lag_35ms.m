function entries = tuned_gains_lag_35ms()
%TUNED_GAINS_LAG_35MS PID gains tuned for the x500 with a motor lag of 35 ms, beside the PX4 defaults (one dictionary entry, #361).
%   Only the parameters that differ from config/ctrl/px4_default_gains.m, with the names and units of PX4 v1.18.0. Not the default: a run
%   takes them with
%      cfg.gains = tuned_gains_lag_35ms().tuned_gains_lag_35ms;  cfg.motor_params = "motor_params_lag_35ms";
%   Tuned in simulation without sensor noise, for motors without tilt; not flown on a vehicle. P, D and the yaw filter are higher than
%   the defaults, so they pass more gyro noise to the motors.
%   MC_YAWRATE_MAX keeps a yaw step from hover off the motor limits: a large heading error asks for the rate limit at once, and the
%     yaw torque command is then MC_YAWRATE_P x MC_YAWRATE_MAX in rad/s = 0.5 x 0.873 = 0.44 before the vehicle turns. At hover the
%     motors have room for about 0.40; the vehicle already turns when the filters let the command through, so it stays below.
%     Not covered: a step back while the vehicle turns at full rate (twice the rate error), or a yaw step during a hard tilt or climb.
%   MPC_YAWRAUTO_MAX: smoothed turns must not ask for more than MC_YAWRATE_MAX.
    entries.tuned_gains_lag_35ms = struct( ...
        "MC_ROLLRATE_P", 0.18, "MC_ROLLRATE_I", 0.3, "MC_ROLLRATE_D", 0.004, ...
        "MC_PITCHRATE_P", 0.18, "MC_PITCHRATE_I", 0.3, "MC_PITCHRATE_D", 0.004, ...
        "MC_YAWRATE_P", 0.5, "MC_YAWRATE_I", 0.2, "MC_YAW_TQ_CUTOFF", 6, ...               % CUTOFF in Hz
        "MC_YAWRATE_MAX", 50, "MPC_YAWRAUTO_MAX", 50, ...                                  % deg/s
        "MC_ROLL_P", 6.5, "MC_PITCH_P", 6.5, ...                                           % 1/s
        "MPC_XY_VEL_P_ACC", 2.8, "MPC_XY_VEL_I_ACC", 0.6, "MPC_XY_VEL_D_ACC", 0.15, ...    % m/s^2 per m/s, per m (I), per m/s^2 (D)
        "MPC_Z_P", 1.4);                                                                   % 1/s
end
