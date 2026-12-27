function battery_universal(p)
%BATTERY_UNIVERSAL Figure 2 of docs/live/math_battery.m: equation (10) and the load of the form; p from battery_data.
    r = battery_results(p);
    share = 1 - linspace(1, 0, 200).^2;   % dense near one, where the curve is steep
    clf
    plot(share, (1 + sqrt(1 - share)) / 2, "-", p.load_power_w / r.power_max, r.loaded / r.voltage, "ko", LineWidth=1.5, MarkerSize=8)
    ylim([0.4 1.05])
    xlabel("P/P_{max} (1)")
    ylabel("V_{bus}/V_0 (1)")
    legend("Theory (10)", "Load of the form", Location="southwest")
    grid on
end
