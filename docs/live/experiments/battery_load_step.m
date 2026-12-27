function result = battery_load_step(p)
%BATTERY_LOAD_STEP Experiment 2 of docs/live/math_battery.m: a larger load for a while, theory and model; p from battery_data.
%   Fields: time (s), current (A), voltage, theory (3xN, V, levels 0 to 2, equation (5)).
    r = battery_results(p);
    b = p.battery_params;
    tau = b.polarization_time_constant_s;
    top = r.voltage / (2 * r.total);   % A, current of the largest power
    low = r.current;
    high = low + min(2 * low, (top - low) / 2);
    used = (5 * low + 3 * high) * tau;
    shrink = min(1, 0.8 * b.initial_state_of_charge * r.charge / used);   % a small battery is not emptied
    steps = shrink * [low, high - low, low - high];
    starts = [0 2 5] * tau;
    dt = tau / 100;
    time = (0:800) * dt;
    current = zeros(size(time));
    taken = zeros(size(time));
    inside = zeros(size(time));
    for k = 1:3
        since = max(0, time - starts(k));
        current = current + steps(k) * (time >= starts(k) - dt / 2);
        taken = taken + steps(k) * since;
        inside = inside + r.slow * steps(k) * (1 - exp(-since / tau));
    end
    level1 = b.cells_in_series * r.cell(b.initial_state_of_charge - taken / r.charge) - r.resistance * current;
    result = struct("time", time, "current", current, "voltage", battery_levels(p, current, dt), ...
        "theory", [b.bus_voltage_v * ones(size(time)); level1; level1 - inside]);
    tiledlayout(2, 1, TileSpacing="compact")
    nexttile
    battery_plot_levels(time, result.theory, result.voltage, 60)
    nexttile
    plot(time, current, "k-", LineWidth=1.5)
    ylim([0 1.15 * max(current)])
    xlabel("Time (s)")
    ylabel("Current i_{pack} (A)")
    grid on
end
