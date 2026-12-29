function entries = motor_params_lag_35ms()
%MOTOR_PARAMS_LAG_35MS X500 motors with a lag close to published values, next to the default motor_params (one dictionary entry).
%   Chosen for a run with cfg.motor_params = "motor_params_lag_35ms" (models.loopSetup) or rotor_params("motor_params_lag_35ms").
%   Everything that is not listed here (thrust constant, moment ratio, speed range, inertia, current limits) is the default.
%   time_constant_up_s 0.035: Gauthier, Biederman, Gyovai and Wilhelm, arXiv 2312.09981v1, section III.C and Fig. 3: the
%     authors adjusted the lag of the rotor speed to 35 ms so that its step response crosses half height together with
%     their motor model (885 rpm/V, 9x4.5 propeller, 16 V). So it is fitted to a model, not measured. Their thrust
%     measurement of an AIR 2216/880 with a 10x4.5 propeller settles in "many 10's of milliseconds" (section IV.B). For
%     comparison: 65 ms identified in flight for a heavier quadrotor of 3.35 kg (Eschmann, Albani and Loianno, arXiv
%     2404.07837v2, Fig. 8); their model has no separate command delay, so one would be in the 65 ms.
%   time_constant_down_s 0.035: ASSUMED equal to the value for speeding up; neither source separates the two.
%   command_delay_s 0: ASSUMED; the 2 ms from the allocator to the ESC exist without it. cfg.command_delay_s sets another value.
%   winding_resistance_ohm 0.16: ASSUMED, winding, ESC and leads together. Data sheets of 2216 motors near 900 rpm/V list 0.10 to
%     0.135 ohm (without saying between which leads) (T-Motor AIR2216II KV920 0.115, MT2216-11 KV900 0.135, Hitec 2216/20 0.103); the
%     fit in arXiv 2312.09981 gives 0.35 ohm, with which this propeller could not reach 1000 rad/s at 14.8 V. Read by motor dcMotor only.
%     With 0.16 ohm the motor alone has a lag of 36 ms at hover; the ESC takes off the last 1 ms.
%     The ESC gains can only make the motor faster than it is by itself (propulsion.escMotorCalibration): below 0.153 ohm it
%     is faster than 35 ms (0.10 ohm: 25 ms).
    motor = motor_params().motor_params;            % output range SIM_GZ_EC_* as the default
    motor.time_constant_up_s = 0.035;               % s
    motor.time_constant_down_s = 0.035;             % s
    motor.command_delay_s = 0;                      % s, 0 to 0.010
    motor.winding_resistance_ohm = 0.16;            % ohm
    entries.motor_params_lag_35ms = motor;
end
