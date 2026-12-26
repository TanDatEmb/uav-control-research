function r = mission_results(c)
%MISSION_RESULTS Quantities of docs/live/math_mission.m from its equations, c from mission_data. Never calls the program.
%   Fields: delay_rate, delay_acceleration (3, s), start (-g/P_v, m/s), lift (8, s after the start of the ramp), hold (t_c, s), landed (10, s).
    g = c.gains;
    r.delay_rate = sqrt(2) / (2 * pi * g.IMU_GYRO_CUTOFF);
    r.delay_acceleration = 1 / (2 * pi * g.IMU_DGYRO_CUTOFF);
    r.start = -c.g / g.MPC_Z_VEL_P_ACC;
    r.lift = g.MPC_TKO_RAMP_T / (1 + g.MPC_Z_VEL_P_ACC * g.MPC_Z_VEL_MAX_UP / c.g);
    r.hold = 1 / 3;   % hold time of the conditions in ctrl.landDetector
    r.landed = 3 * r.hold;
end
