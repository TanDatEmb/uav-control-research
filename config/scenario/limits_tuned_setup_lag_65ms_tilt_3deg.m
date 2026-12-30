function entries = limits_tuned_setup_lag_65ms_tilt_3deg()
%LIMITS_TUNED_SETUP_LAG_65MS_TILT_3DEG The limits of the tuned set at 65 ms: the ones at 35 ms (Owner, 2026-12-30, #357).
%   The table the Owner approved has one column of proposed limits for both lags. This file is a name so that run_campaign finds them for the
%   65 ms setup; it follows limits_tuned_setup_lag_35ms_tilt_3deg.m, whose basis lists the flights at both lags (PR 377).
    own = limits_tuned_setup_lag_35ms_tilt_3deg().limits_tuned_setup_lag_35ms_tilt_3deg;
    entries.limits_tuned_setup_lag_65ms_tilt_3deg = own;
end
