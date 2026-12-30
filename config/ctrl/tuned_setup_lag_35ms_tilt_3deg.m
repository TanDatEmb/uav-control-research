function entries = tuned_setup_lag_35ms_tilt_3deg()
%TUNED_SETUP_LAG_35MS_TILT_3DEG Tuned PID gains, motor lag of 35 ms and 3 deg motor tilt, loaded together (one dictionary entry, #361).
%   A struct of cfg fields. A run takes all of them with
%      setup = tuned_setup_lag_35ms_tilt_3deg().tuned_setup_lag_35ms_tilt_3deg;
%      for name = string(fieldnames(setup))', cfg.(name) = setup.(name); end
%   For a campaign case give the tilt to the case first, cfg = case_config(c, setup.motor_tilt_deg), so that the hover thrust carries the
%   weight with tilted motors (tools/case_config.m); then load the setup. Without that, a hover case with the position loop open sinks.
%   Load it before any override of single gains (cfg.gains replaces the whole struct), and with cfg.profile x500_corrected, the one K is for.
%   Owner decision 2026-12-30 on #359: 3 deg on all four motors, as the tuned gains of config/ctrl/tuned_gains_lag_35ms.m need.
%   gains: those gains, and MC_YAWRATE_K 0.5545, the value that alloc.yawGainForTilt suggests for 3 deg on all four motors of
%     x500_corrected: it keeps the yaw loop gain of upright motors, so yaw steps and turns respond as without tilt. P, I and D of the
%     yaw loop all scale with K; MC_YAWRATE_FF and MC_YR_INT_LIM do not (alloc.yawGainForTilt).
%   motor_tilt_deg 3: the smallest tested angle (0, 2, 3, 5, and two unequal sets) with which a direct 90 deg turn with MC_YAWRATE_MAX 100 deg/s (run_loop, #359) gets all the
%     yaw torque it asks for; 5 deg disturbs a little more in wind. See the last comment of #359 for the flights.
%   The PX4 defaults (0 deg, MC_YAWRATE_K 1) and config/ctrl/tuned_gains_lag_35ms.m (0 deg) stay as they are.
%   Simulation only: the model has no airflow between propeller and arm and no bending of the arms, and the vehicle was not flown.
    gains = tuned_gains_lag_35ms().tuned_gains_lag_35ms;
    gains.MC_YAWRATE_K = 0.5545;                      % yaw effectiveness at 0 deg over the one at 3 deg
    entries.tuned_setup_lag_35ms_tilt_3deg = struct( ...
        "gains", gains, ...
        "motor_params", "motor_params_lag_35ms", ...
        "motor_tilt_deg", 3);                         % deg, all four motors
end
