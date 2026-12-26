function p = environment_data(p, value)
%ENVIRONMENT_DATA The form of docs/live/math_environment.m: air, airframe and battery, for any values (issue #321).
%   p = environment_data(project, W=..., h=..., ...) takes the parameters of the project (home_setup) and puts the given values in
%   their place; [] keeps the value of the project. All parts are set to their most detailed level. The files of config/ do not change.
%   dT K, W m/s, h m, m kg, Ax Ay Az m^2, Ns Np 1, C A h, Rc Rw R1 ohm, tau1 s.
    arguments
        p (1, 1) struct
        value.dT double {mustBeScalarOrEmpty, mustBeInRange(value.dT, -60, 60)} = []
        value.W (1, 1) double {mustBePositive} = 5
        value.h (1, 1) double {mustBeInRange(value.h, 3.048, 304.8)} = 10   % range of equation (5)
        value.m double {mustBeScalarOrEmpty, mustBePositive} = []
        value.Ax double {mustBeScalarOrEmpty, mustBePositive} = []
        value.Ay double {mustBeScalarOrEmpty, mustBePositive} = []
        value.Az double {mustBeScalarOrEmpty, mustBePositive} = []
        value.Ns double {mustBeScalarOrEmpty, mustBePositive, mustBeInteger} = []
        value.Np double {mustBeScalarOrEmpty, mustBePositive, mustBeInteger} = []
        value.C double {mustBeScalarOrEmpty, mustBePositive} = []
        value.Rc double {mustBeScalarOrEmpty, mustBeNonnegative} = []
        value.Rw double {mustBeScalarOrEmpty, mustBeNonnegative} = []
        value.R1 double {mustBeScalarOrEmpty, mustBeNonnegative} = []
        value.tau1 double {mustBeScalarOrEmpty, mustBePositive} = []
    end
    p.environment.level.atmosphere = env.AtmosphereModel.isaAltitude;
    p.environment.level.wind = env.WindModel.dryden;
    p.environment.temperature_offset_k = pick(value.dT, p.environment.temperature_offset_k);
    p.environment.wind_ned_m_s = [value.W; 0; 0];
    p.gust_height_m = value.h;
    p.mass_properties.mass_kg = pick(value.m, p.mass_properties.mass_kg);
    p.vehicle = plant.withMassProperties(p.vehicle, p.mass_properties);
    p.body_aero_params.level.body_aero = aero.BodyAeroModel.quadraticDrag;
    area = p.body_aero_params.drag_area_m2;
    p.body_aero_params.drag_area_m2 = [pick(value.Ax, area(1)); pick(value.Ay, area(2)); pick(value.Az, area(3))];
    b = p.battery_params;
    b.level.battery = power.BatteryModel.thevenin;
    b.cells_in_series = pick(value.Ns, b.cells_in_series);
    b.cells_in_parallel = pick(value.Np, b.cells_in_parallel);
    b.cell_capacity_ah = pick(value.C, b.cell_capacity_ah);
    b.ohmic_resistance_cell_ohm = pick(value.Rc, b.ohmic_resistance_cell_ohm);
    b.wiring_resistance_ohm = pick(value.Rw, b.wiring_resistance_ohm);
    b.polarization_resistance_cell_ohm = pick(value.R1, b.polarization_resistance_cell_ohm);
    b.polarization_time_constant_s = pick(value.tau1, b.polarization_time_constant_s);
    p.battery_params = b;
end

function value = pick(value, default)
    if isempty(value), value = default; end
end
