function c = control_data(p, k, value)
%CONTROL_DATA The form of docs/live/math_control.m: vehicle and gains, for any values (issue #321).
%   c = control_data(project, gains, b=..., Prate=..., ...) takes the parameters of the project (home_setup) and puts the given values
%   in their place; [] keeps the value of the project. The files of config/ do not change.
%   c: b (rad/s^2), taum (s), g (m/s^2), gains (all gains of the controllers, with the given ones), dt1, dt2, dt3 (s).
    arguments
        p (1, 1) struct
        k (1, 1) struct
        value.b double {mustBeScalarOrEmpty, mustBePositive} = []
        value.taum double {mustBeScalarOrEmpty, mustBePositive} = []
        value.Prate double {mustBeScalarOrEmpty, mustBePositive} = []
        value.Irate double {mustBeScalarOrEmpty, mustBeNonnegative} = []
        value.Drate double {mustBeScalarOrEmpty, mustBeNonnegative} = []
        value.Patt double {mustBeScalarOrEmpty, mustBePositive} = []
        value.wref double {mustBeScalarOrEmpty, mustBePositive} = []
        value.Pvel double {mustBeScalarOrEmpty, mustBePositive} = []
        value.Ivel double {mustBeScalarOrEmpty, mustBeNonnegative} = []
        value.Dvel double {mustBeScalarOrEmpty, mustBeNonnegative} = []
        value.Ppos double {mustBeScalarOrEmpty, mustBePositive} = []
        value.vmax double {mustBeScalarOrEmpty, mustBePositive} = []
        value.tilt double {mustBeScalarOrEmpty, mustBePositive, mustBeLessThan(value.tilt, 90)} = []
    end
    r = allocation_results(p);
    c.b = pick(value.b, 2 * r.a_x * r.roll / p.mass_properties.inertia_kg_m2(1, 1));   % a request of 1 moves each motor by a_x
    c.taum = pick(value.taum, p.propulsion.time_constant_up_s);
    c.g = p.vehicle.gravity_m_s2;
    g = k.gains;
    all = g.MC_ROLLRATE_K;
    g.MC_ROLLRATE_K = 1;
    g.MC_ROLLRATE_P = pick(value.Prate, all * g.MC_ROLLRATE_P);
    g.MC_ROLLRATE_I = pick(value.Irate, all * g.MC_ROLLRATE_I);
    g.MC_ROLLRATE_D = pick(value.Drate, all * g.MC_ROLLRATE_D);
    g.MC_ROLL_P = pick(value.Patt, g.MC_ROLL_P);
    g.MC_REF_W_N = pick(value.wref, g.MC_REF_W_N);
    g.MPC_XY_VEL_P_ACC = pick(value.Pvel, g.MPC_XY_VEL_P_ACC);
    g.MPC_XY_VEL_I_ACC = pick(value.Ivel, g.MPC_XY_VEL_I_ACC);
    g.MPC_XY_VEL_D_ACC = pick(value.Dvel, g.MPC_XY_VEL_D_ACC);
    g.MPC_XY_P = pick(value.Ppos, g.MPC_XY_P);
    g.MPC_XY_VEL_MAX = pick(value.vmax, g.MPC_XY_VEL_MAX);
    g.MPC_TILTMAX_AIR = pick(value.tilt, g.MPC_TILTMAX_AIR);
    g.MC_ROLLRATE_FF = 0;   % not in equation (3)
    c.gains = g;
    [c.dt1, c.dt2, c.dt3] = deal(p.dt1, p.dt2, p.dt3);
end

function value = pick(value, default)
    if isempty(value), value = default; end
end
