function result = battery_discharge(p)
%BATTERY_DISCHARGE Experiment 1 of docs/live/math_battery.m: discharge with a constant current, theory and model; p from battery_data.
%   Fields: time (s), current (A), voltage, theory (3xN, V, levels 0 to 2, equation (6)).
    r = battery_results(p);
    b = p.battery_params;
    count = 1000;
    dt = r.time / count;
    time = (0:count) * dt;
    level1 = b.cells_in_series * r.cell(b.initial_state_of_charge - r.current * time / r.charge) - r.resistance * r.current;
    level2 = level1 - r.slow * r.current * (1 - exp(-time / b.polarization_time_constant_s));
    result = struct("time", time, "current", r.current, "voltage", battery_levels(p, r.current * ones(size(time)), dt), ...
        "theory", [b.bus_voltage_v * ones(size(time)); level1; level2]);
    clf
    battery_plot_levels(time / 60, result.theory, result.voltage, 30)
    xlabel("Time (min)")
end
