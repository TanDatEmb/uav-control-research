function entries = limits_tuned_setup_lag_65ms_tilt_3deg()
%LIMITS_TUNED_SETUP_LAG_65MS_TILT_3DEG The limits of the tuned set are the same at 35 and 65 ms (Owner, 2026-12-30, #357).
%   See limits_tuned_setup_lag_35ms_tilt_3deg.m; the basis there lists the flights at both lags.
    own = limits_tuned_setup_lag_35ms_tilt_3deg().limits_tuned_setup_lag_35ms_tilt_3deg;
    entries.limits_tuned_setup_lag_65ms_tilt_3deg = own;
end
