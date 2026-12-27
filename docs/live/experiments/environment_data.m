function p = environment_data(p, value)
%ENVIRONMENT_DATA The form of docs/live/math_environment.m: air and airframe, for any values (issue #321).
%   p = environment_data(project, W=..., h=..., ...) takes the parameters of the project (home_setup) and puts the given values in
%   their place; [] keeps the value of the project. All parts are set to their most detailed level. The files of config/ do not change.
%   dT K, W W20 m/s, h m, m kg, Ax Ay Az m^2.
    arguments
        p (1, 1) struct
        value.dT double {mustBeScalarOrEmpty, mustBeInRange(value.dT, -60, 60)} = []
        value.W (1, 1) double {mustBePositive} = 5
        value.W20 double {mustBeScalarOrEmpty, mustBePositive} = []
        value.h (1, 1) double {mustBeInRange(value.h, 3.048, 304.8)} = 10   % range of equation (5)
        value.m double {mustBeScalarOrEmpty, mustBePositive} = []
        value.Ax double {mustBeScalarOrEmpty, mustBePositive} = []
        value.Ay double {mustBeScalarOrEmpty, mustBePositive} = []
        value.Az double {mustBeScalarOrEmpty, mustBePositive} = []
    end
    p.environment.level.atmosphere = env.AtmosphereModel.isaAltitude;
    p.environment.level.wind = env.WindModel.dryden;
    p.environment.temperature_offset_k = pick(value.dT, p.environment.temperature_offset_k);
    p.environment.wind_ned_m_s = [value.W; 0; 0];
    p.environment.wind_speed_20ft_m_s = pick(value.W20, p.environment.wind_speed_20ft_m_s);   % NaN: the mean wind
    p.gust_height_m = value.h;
    p.gust_seed = scenario_first_flight().scenario_first_flight.seed;   % of the case that home_setup reads
    p.mass_properties.mass_kg = pick(value.m, p.mass_properties.mass_kg);
    p.vehicle = plant.withMassProperties(p.vehicle, p.mass_properties);
    p.body_aero_params.level.body_aero = aero.BodyAeroModel.quadraticDrag;
    area = p.body_aero_params.drag_area_m2;
    p.body_aero_params.drag_area_m2 = [pick(value.Ax, area(1)); pick(value.Ay, area(2)); pick(value.Az, area(3))];
end

function value = pick(value, default)
    if isempty(value), value = default; end
end
