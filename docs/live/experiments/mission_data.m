function c = mission_data(p, k, value)
%MISSION_DATA The form of docs/live/math_mission.m: filters, takeoff and landing, for any values (issue #321).
%   c = mission_data(project, gains, fc=..., tramp=..., ...) takes the parameters of the project (home_setup) and puts the given values
%   in their place; [] keeps the value of the project. The files of config/ do not change.
%   c: g (m/s^2), gains (with the given ones), dt1, dt3 (s), taum (s, motors, for comparison).
    arguments
        p (1, 1) struct
        k (1, 1) struct
        value.fc double {mustBeScalarOrEmpty, mustBePositive} = []
        value.fd double {mustBeScalarOrEmpty, mustBePositive} = []
        value.tspool double {mustBeScalarOrEmpty, mustBeNonnegative} = []
        value.tramp double {mustBeScalarOrEmpty, mustBePositive} = []
        value.vmax double {mustBeScalarOrEmpty, mustBePositive} = []
        value.Pv double {mustBeScalarOrEmpty, mustBePositive} = []
        value.Iv double {mustBeScalarOrEmpty, mustBeNonnegative} = []
        value.vland double {mustBeScalarOrEmpty, mustBePositive} = []
    end
    g = k.gains;
    g.IMU_GYRO_CUTOFF = pick(value.fc, g.IMU_GYRO_CUTOFF);
    g.IMU_DGYRO_CUTOFF = pick(value.fd, g.IMU_DGYRO_CUTOFF);
    g.COM_SPOOLUP_TIME = pick(value.tspool, g.COM_SPOOLUP_TIME);
    g.MPC_TKO_RAMP_T = pick(value.tramp, g.MPC_TKO_RAMP_T);
    g.MPC_Z_VEL_MAX_UP = pick(value.vmax, g.MPC_Z_VEL_MAX_UP);
    g.MPC_Z_VEL_P_ACC = pick(value.Pv, g.MPC_Z_VEL_P_ACC);
    g.MPC_Z_VEL_I_ACC = pick(value.Iv, g.MPC_Z_VEL_I_ACC);
    g.MPC_LAND_SPEED = pick(value.vland, g.MPC_LAND_SPEED);
    if max(g.IMU_GYRO_CUTOFF, g.IMU_DGYRO_CUTOFF) >= 1 / (2 * p.dt1)
        error("mission_data:cutoff", "A cutoff must be below half the sampling frequency, %.4g Hz.", 1 / (2 * p.dt1))
    end
    c = struct("g", p.vehicle.gravity_m_s2, "gains", g, "dt1", p.dt1, "dt3", p.dt3, "taum", p.propulsion.time_constant_up_s);
    r = mission_results(c);
    if r.beta < 0 || r.lift > g.MPC_TKO_RAMP_T
        error("mission_data:ramp", "Equation (8) does not hold: the integral gain is too large for this ramp, or the ramp ends before the lift-off.")
    end
end

function value = pick(value, default)
    if isempty(value), value = default; end
end
