function p = motor_data(p, value)
%MOTOR_DATA The form of docs/live/math_motor.m: parameters of one motor, for any motor (issue #321).
%   p = motor_data(project, Kv=..., Rm=..., ...) takes the parameters of the project (home_setup) and puts the given values in their
%   place; [] keeps the value of the project. The motor constant follows from Kv and the gains from equation (13), computed by
%   propulsion.escMotorCalibration as for the model. The files of config/ do not change.
%   Kv rpm/V, Rm ohm, i0 A, Jr kg m^2, kQ N m s^2/rad^2, Vbus V, imax A, ibrake A, omegah rad/s, omegamax rad/s, taum s.
    arguments
        p (1, 1) struct
        value.Kv double {mustBeScalarOrEmpty, mustBePositive} = []
        value.Rm double {mustBeScalarOrEmpty, mustBePositive} = []
        value.i0 double {mustBeScalarOrEmpty, mustBeNonnegative} = []
        value.Jr double {mustBeScalarOrEmpty, mustBePositive} = []
        value.kQ double {mustBeScalarOrEmpty, mustBePositive} = []
        value.Vbus double {mustBeScalarOrEmpty, mustBePositive} = []
        value.imax double {mustBeScalarOrEmpty, mustBePositive} = []
        value.ibrake double {mustBeScalarOrEmpty, mustBePositive} = []
        value.omegah double {mustBeScalarOrEmpty, mustBePositive} = []
        value.omegamax double {mustBeScalarOrEmpty, mustBePositive} = []
        value.taum double {mustBeScalarOrEmpty, mustBePositive} = []
    end
    m = p.propulsion.motor;
    m.motor_kv_rpm_v = pick(value.Kv, m.motor_kv_rpm_v);
    m.winding_resistance_ohm = pick(value.Rm, m.winding_resistance_ohm);
    m.no_load_current_a = pick(value.i0, m.no_load_current_a);
    m.rotor_inertia_kg_m2 = pick(value.Jr, m.rotor_inertia_kg_m2);
    m.esc_current_max_a = pick(value.imax, m.esc_current_max_a);
    m.esc_brake_current_max_a = pick(value.ibrake, m.esc_brake_current_max_a);
    p.propulsion.rotor_moment_coeff_nm_s2 = pick(value.kQ, p.propulsion.rotor_moment_coeff_nm_s2);
    p.battery_params.bus_voltage_v = pick(value.Vbus, p.battery_params.bus_voltage_v);
    p.propulsion.SIM_GZ_EC_MAX = pick(value.omegamax, p.propulsion.SIM_GZ_EC_MAX);
    tau = pick(value.taum, p.propulsion.time_constant_up_s);
    p.propulsion.time_constant_up_s = tau;
    p.propulsion.time_constant_down_s = tau;   % equation (17) has one time constant
    p.motor_operating_speed_rad_s = pick(value.omegah, hover_speed(p));
    p.propulsion.motor = propulsion.escMotorCalibration(m, p.propulsion.rotor_moment_coeff_nm_s2, p.motor_operating_speed_rad_s, ...
        tau, p.battery_params.bus_voltage_v);
    r = motor_results(p);
    if p.motor_operating_speed_rad_s >= min(r.omega_top, p.propulsion.SIM_GZ_EC_MAX)
        error("motor_data:operatingSpeed", "The motor cannot reach the speed in hover: omegah %.4g, highest speed at this voltage and current limit %.4g, highest command %.4g rad/s.", ...
            p.motor_operating_speed_rad_s, r.omega_top, p.propulsion.SIM_GZ_EC_MAX)
    end
end

function value = pick(value, default)
    if isempty(value), value = default; end
end
