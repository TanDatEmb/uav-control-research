function result = environment_battery(p)
%ENVIRONMENT_BATTERY Experiment 4 of docs/live/math_environment.m: a load on the battery, theory and model; p from environment_data.
%   Fields: time (s), current (A), voltage, theory (V, equation (16)).
    r = environment_results(p);
    b = p.battery_params;
    tau = b.polarization_time_constant_s;
    current = r.voltage / (10 * (r.resistance + r.slow));
    current = min(current, 0.8 * b.initial_state_of_charge * 3600 * b.cells_in_parallel * b.cell_capacity_ah / (5 * tau));   % not empty
    dt = tau / 100;
    time = (0:1000) * dt;
    off = 5 * tau;
    load = current * (time < off - dt / 2);
    charge = b.initial_state_of_charge - current * min(time, off) / (3600 * b.cells_in_parallel * b.cell_capacity_ah);
    inside = r.slow * current * (1 - exp(-min(time, off) / tau)) .* exp(-max(time - off, 0) / tau);
    result = struct("time", time, "current", load, "voltage", zeros(size(time)), ...
        "theory", b.cells_in_series * interp1(b.ocv_soc_breakpoints, b.ocv_cell_v, charge) - r.resistance * load - inside);
    s = power.batteryStepInit(b);
    for n = 1:numel(time)
        [bus, ~, s] = power.batteryStep(load(n), s, b, dt);
        result.voltage(n) = bus.bus_voltage_v;
    end
    few = 1:25:numel(time);
    tiledlayout(1, 2, TileSpacing="compact")
    nexttile
    plot(time, result.theory, "-", time(few), result.voltage(few), "o", LineWidth=1.5, MarkerSize=4)
    xlabel("Time (s)")
    ylabel("Voltage V (V)")
    legend("Theory (16)", "Model", Location="southoutside")
    grid on
    nexttile
    fine = linspace(0, 1, 200);
    plot(fine, interp1(b.ocv_soc_breakpoints, b.ocv_cell_v, fine), LineWidth=1.5)
    xlabel("State of charge S (1)")
    ylabel("Cell without load U(S) (V)")
    grid on
end
