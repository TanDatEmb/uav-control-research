function entries = tuned_setup_lag_65ms_tilt_3deg()
%TUNED_SETUP_LAG_65MS_TILT_3DEG The setup of tuned_setup_lag_35ms_tilt_3deg.m with the motor file of 65 ms (one dictionary entry, #357).
%   Same tuned gains, MC_YAWRATE_K and 3 deg tilt; only motor_params differs. Used to check the limits of #357 at the slower end:
%   run_campaign(cases, 1, Setup="tuned_setup_lag_65ms_tilt_3deg"), limits as for 35 ms (limits_tuned_setup_lag_65ms_tilt_3deg.m).
    setup = tuned_setup_lag_35ms_tilt_3deg().tuned_setup_lag_35ms_tilt_3deg;
    setup.motor_params = "motor_params_lag_65ms";
    entries.tuned_setup_lag_65ms_tilt_3deg = setup;
end
