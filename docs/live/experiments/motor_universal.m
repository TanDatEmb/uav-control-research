function motor_universal(p)
%MOTOR_UNIVERSAL Figure 2 of docs/live/math_motor.m: the speed response of every motor, equation (14), and the overshoot; p marks one motor.
    r = motor_results(p);
    x = linspace(0, 15, 600);
    tiledlayout(1, 2, TileSpacing="compact")
    nexttile
    hold on
    for ratio = [0 0.5 1]
        plot(x, 1 - speed_error(x, ratio), LineWidth=1.5, DisplayName="\tau_m/\tau_0 = " + ratio)
    end
    plot(x, 1 - speed_error(x, r.ratio), "k--", LineWidth=1.5, DisplayName="this motor")
    xlabel("Time t/\tau_m (1)")
    ylabel("Speed change/step (1)")
    legend(Location="southeast")
    grid on
    nexttile
    ratios = linspace(0, 1, 60);
    peak = arrayfun(@(q) max(0, max(1 - speed_error(linspace(0, 60, 6001), q)) - 1), ratios);
    plot(ratios, 100 * peak, LineWidth=1.5)
    hold on
    plot(min(r.ratio, 1), 100 * r.overshoot, "ko", LineWidth=1.5, MarkerSize=8)
    xlabel("\tau_m/\tau_0 (1)")
    ylabel("Overshoot (% of the step)")
    grid on
end
