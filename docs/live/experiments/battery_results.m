function r = battery_results(p)
%BATTERY_RESULTS Quantities of docs/live/math_battery.m from its equations, p from battery_data. Never calls the model.
%   Fields: cell (function of the charge, V), charge (A s), voltage (2) at the start, energy (3, J), resistance (4), slow (ohm, slow part
%   of the battery), total (7), power_max (9), current (8), loaded (V, voltage under the lasting load), time (11, s), loop (12).
    b = p.battery_params;
    ratio = b.cells_in_series / b.cells_in_parallel;
    soc = b.ocv_soc_breakpoints;
    r.cell = @(s) interp1(soc, b.ocv_cell_v, min(max(s, 0), 1));
    r.charge = 3600 * b.cells_in_parallel * b.cell_capacity_ah;
    start = b.initial_state_of_charge;
    r.voltage = b.cells_in_series * r.cell(start);
    points = [soc(soc < start), start];
    r.energy = b.cells_in_series * r.charge * trapz(points, r.cell(points));
    r.resistance = ratio * b.ohmic_resistance_cell_ohm + b.wiring_resistance_ohm;
    r.slow = ratio * b.polarization_resistance_cell_ohm;
    r.total = r.resistance + r.slow;
    r.power_max = r.voltage^2 / (4 * r.total);
    r.current = (r.voltage - sqrt(max(0, r.voltage^2 - 4 * r.total * p.load_power_w))) / (2 * r.total);
    r.loaded = r.voltage - r.total * r.current;
    r.time = r.charge * start / r.current;
    r.loop = p.motor_count * r.resistance / p.motor_resistance_ohm;
end
