function r = control_results(c)
%CONTROL_RESULTS Quantities of docs/live/math_control.m from its equations, c from control_data. Never calls the controllers.
%   Fields: rate, attitude, velocity, position (bandwidths, rad/s), zeta_rate (5), zeta_attitude, zeta_position (2), wind (11, m for
%   1 m/s^2), acceleration (14, m/s^2).
    g = c.gains;
    r.rate = c.b * g.MC_ROLLRATE_P / (1 + c.b * g.MC_ROLLRATE_D);
    r.attitude = g.MC_ROLL_P;
    r.velocity = g.MPC_XY_VEL_P_ACC / (1 + g.MPC_XY_VEL_D_ACC);
    r.position = g.MPC_XY_P;
    r.zeta_rate = (1 + c.b * g.MC_ROLLRATE_D) / (2 * sqrt(c.b * g.MC_ROLLRATE_P * c.taum));
    r.zeta_attitude = sqrt(r.rate / r.attitude) / 2;
    r.zeta_position = sqrt(r.velocity / r.position) / 2;
    r.wind = 1 / (g.MPC_XY_VEL_P_ACC * g.MPC_XY_P);
    r.acceleration = c.g * min(tan(frames.degToRad(g.MPC_TILTMAX_AIR)), sqrt((g.MPC_THR_MAX / g.MPC_THR_HOVER)^2 - 1));
end
