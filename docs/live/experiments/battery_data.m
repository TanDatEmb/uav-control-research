function p = battery_data(p, value)
%BATTERY_DATA The form of docs/live/math_battery.m: parameters of one battery and its load, for any battery (issue #321).
%   p = battery_data(project, Ns=..., Qn=..., ...) takes the parameters of the project (home_setup) and puts the given values in
%   their place; [] keeps the value of the project. The files of config/ do not change.
%   Ns Np 1, Qn A h, S0 1, R0 Rw R1 ohm, tau1 s, Vbus V, S Voc rows (1, V), P W, N 1, Rm ohm. Adds load_power_w, motor_count,
%   motor_resistance_ohm and motor_constant to p. An empty P is the power of the motors of the project in hover (docs/live/math_motor.m).
    arguments
        p (1, 1) struct
        value.Ns double {mustBeScalarOrEmpty, mustBeFinite, mustBePositive, mustBeInteger} = []
        value.Np double {mustBeScalarOrEmpty, mustBeFinite, mustBePositive, mustBeInteger} = []
        value.Qn double {mustBeScalarOrEmpty, mustBeFinite, mustBePositive} = []
        value.S0 double {mustBeScalarOrEmpty, mustBeFinite, mustBePositive, mustBeLessThanOrEqual(value.S0, 1)} = []
        value.R0 double {mustBeScalarOrEmpty, mustBeFinite, mustBePositive} = []
        value.Rw double {mustBeScalarOrEmpty, mustBeFinite, mustBeNonnegative} = []
        value.R1 double {mustBeScalarOrEmpty, mustBeFinite, mustBeNonnegative} = []
        value.tau1 double {mustBeScalarOrEmpty, mustBeFinite, mustBePositive} = []
        value.Vbus double {mustBeScalarOrEmpty, mustBeFinite, mustBePositive} = []
        value.S double = []
        value.Voc double = []
        value.P double {mustBeScalarOrEmpty, mustBeFinite, mustBePositive} = []
        value.N double {mustBeScalarOrEmpty, mustBeFinite, mustBePositive, mustBeInteger} = []
        value.Rm double {mustBeScalarOrEmpty, mustBeFinite, mustBePositive} = []
    end
    motor = motor_results(motor_data(p));
    hover = p.n_rotor * motor.d_s * p.battery_params.bus_voltage_v * motor.i_s;
    b = p.battery_params;
    b.level.battery = power.BatteryModel.thevenin;
    b.cells_in_series = pick(value.Ns, b.cells_in_series);
    b.cells_in_parallel = pick(value.Np, b.cells_in_parallel);
    b.cell_capacity_ah = pick(value.Qn, b.cell_capacity_ah);
    b.initial_state_of_charge = pick(value.S0, b.initial_state_of_charge);
    b.ohmic_resistance_cell_ohm = pick(value.R0, b.ohmic_resistance_cell_ohm);
    b.wiring_resistance_ohm = pick(value.Rw, b.wiring_resistance_ohm);
    b.polarization_resistance_cell_ohm = pick(value.R1, b.polarization_resistance_cell_ohm);
    b.polarization_time_constant_s = pick(value.tau1, b.polarization_time_constant_s);
    b.bus_voltage_v = pick(value.Vbus, b.bus_voltage_v);
    b.ocv_soc_breakpoints = pick(value.S, b.ocv_soc_breakpoints);
    b.ocv_cell_v = pick(value.Voc, b.ocv_cell_v);
    power.batteryStepInit(b);   % checks the voltage curve
    p.battery_params = b;
    p.load_power_w = pick(value.P, hover);
    p.motor_count = pick(value.N, p.n_rotor);
    p.motor_resistance_ohm = pick(value.Rm, p.propulsion.motor.winding_resistance_ohm);
    p.motor_constant = motor.K;
    r = battery_results(p);
    if p.load_power_w >= r.power_max
        error("battery_data:power", "The battery cannot deliver the load: %.4g W asked for, at most %.4g W.", p.load_power_w, r.power_max)
    end
end

function value = pick(value, default)
    if isempty(value), value = default; end
end
