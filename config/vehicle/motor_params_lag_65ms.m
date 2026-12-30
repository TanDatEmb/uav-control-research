function entries = motor_params_lag_65ms()
%MOTOR_PARAMS_LAG_65MS Motor lag of 65 ms for the x500, next to motor_params_lag_35ms (one dictionary entry, #357).
%   Chosen for a run with cfg.motor_params = "motor_params_lag_65ms" (models.loopSetup) or rotor_params("motor_params_lag_65ms").
%   The slower end of the range that the limits of #357 cover. Everything else is as in motor_params_lag_35ms (and so the default).
%   time_constant_up_s 0.065: identified in flight for a heavier quadrotor of 3.35 kg (Eschmann, Albani and Loianno, arXiv
%     2404.07837v2, Fig. 8); their model has no separate command delay, so one would be inside the 65 ms. A stress case for the x500.
%   time_constant_down_s 0.065: ASSUMED equal to the value for speeding up, as in the 35 ms file.
%   command_delay_s 0, winding_resistance_ohm 0.16: as in the 35 ms file. Do not add cfg.command_delay_s to runs with this file as a rule: the 65 ms
%     of the source already holds the delay.
    motor = motor_params_lag_35ms().motor_params_lag_35ms;   % all values of the 35 ms file ...
    motor.time_constant_up_s = 0.065;               % s, ... but the lag
    motor.time_constant_down_s = 0.065;             % s
    entries.motor_params_lag_65ms = motor;
end
