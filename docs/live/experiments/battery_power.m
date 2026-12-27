function result = battery_power(p)
%BATTERY_POWER Experiment 3 of docs/live/math_battery.m: power and voltage of a lasting load, theory and model; p from battery_data.
%   Fields: current (A), voltage, voltage_theory (V), power, power_theory (W).
    r = battery_results(p);
    b = p.battery_params;
    current = linspace(0, 0.95 * r.voltage / r.total, 25);
    result = struct("current", current, "voltage", zeros(size(current)), "voltage_theory", r.voltage - r.total * current, ...
        "power", [], "power_theory", r.voltage * current - r.total * current.^2);
    for n = 1:numel(current)
        s = power.batteryStepInit(b);
        rested = s.state_of_charge;
        for k = 1:40   % one time constant each, with the charge held
            [bus, ~, s] = power.batteryStep(current(n), s, b, b.polarization_time_constant_s);
            s.state_of_charge = rested;
        end
        result.voltage(n) = bus.bus_voltage_v;
    end
    result.power = result.voltage .* current;
    tiledlayout(1, 2, TileSpacing="compact")
    nexttile
    plot(current, result.power_theory, "-", current, result.power, "o", LineWidth=1.5, MarkerSize=5)
    yline(p.load_power_w, "k:", LineWidth=1.5)
    xlabel("Current i_{pack} (A)")
    ylabel("Power P (W)")
    legend("Theory", "Program", "Load of the form", Location="southoutside")
    grid on
    nexttile
    plot(current, result.voltage_theory, "-", current, result.voltage, "o", LineWidth=1.5, MarkerSize=5)
    ylim([0 1.05 * r.voltage])
    xlabel("Current i_{pack} (A)")
    ylabel("Voltage V_{bus} (V)")
    grid on
end
