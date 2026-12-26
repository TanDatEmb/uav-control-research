function p = propeller_data(p, value)
%PROPELLER_DATA The form of docs/live/math_propeller.m: parameters of one propeller, for any propeller (issue #321).
%   p = propeller_data(project, R=..., kF=..., ...) takes the parameters of the project (home_setup) and puts the given values in
%   their place; [] keeps the value of the project. Pitch and blade drag follow from hover, computed by propulsion.bemtCalibration as
%   for the model. The files of config/ do not change.
%   R m, kF N s^2/rad^2, kQ N m s^2/rad^2, rho0 kg/m^3, sigma 1, a 1/rad, kappa 1, omega0 rad/s.
    arguments
        p (1, 1) struct
        value.R double {mustBeScalarOrEmpty, mustBePositive} = []
        value.kF double {mustBeScalarOrEmpty, mustBePositive} = []
        value.kQ double {mustBeScalarOrEmpty, mustBePositive} = []
        value.rho0 double {mustBeScalarOrEmpty, mustBePositive} = []
        value.sigma double {mustBeScalarOrEmpty, mustBePositive} = []
        value.a double {mustBeScalarOrEmpty, mustBePositive} = []
        value.kappa double {mustBeScalarOrEmpty, mustBeGreaterThanOrEqual(value.kappa, 1)} = []
        value.omega0 double {mustBeScalarOrEmpty, mustBePositive} = []
    end
    b = p.propulsion.blade;
    p.propulsion.motor_thrust_coeff_n_s2 = pick(value.kF, p.propulsion.motor_thrust_coeff_n_s2);
    p.propulsion.rotor_moment_coeff_nm_s2 = pick(value.kQ, p.propulsion.rotor_moment_coeff_nm_s2);
    p.propulsion.blade = propulsion.bemtCalibration(p.propulsion.motor_thrust_coeff_n_s2, p.propulsion.rotor_moment_coeff_nm_s2, ...
        pick(value.rho0, b.reference_density_kg_m3), pick(value.R, b.radius_m), pick(value.sigma, b.solidity), ...
        pick(value.a, b.lift_slope_per_rad), pick(value.kappa, b.induced_power_factor));
    p.propeller_operating_speed_rad_s = pick(value.omega0, hover_speed(p));
    if p.propulsion.blade.profile_drag_coeff <= 0
        error("propeller_data:torque", "The torque coefficient kQ is too small for this thrust and radius: the blades would have no drag.")
    end
end

function value = pick(value, default)
    if isempty(value), value = default; end
end
