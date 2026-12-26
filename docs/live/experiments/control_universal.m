function control_universal(c)
%CONTROL_UNIVERSAL Figure 1 of docs/live/math_control.m: one loop around another, equations (1) and (2); the loops of c are marked.
    r = control_results(c);
    time = linspace(0, 12, 400);
    tiledlayout(1, 2, TileSpacing="compact")
    nexttile
    hold on
    for ratio = [1 2 4]
        x = linear_step([0 1; -ratio -ratio], [0; ratio], time);
        plot(time, x(1, :), LineWidth=1.5, DisplayName="\Omega_i/\Omega_o = " + ratio)
    end
    xlabel("Time \Omega_o t (1)")
    ylabel("Response/step (1)")
    legend(Location="southeast")
    grid on
    nexttile
    ratio = linspace(0.5, 8, 300);
    plot(ratio, overshoot(sqrt(ratio) / 2), LineWidth=1.5, DisplayName="Theory (2)")
    hold on
    marks = {r.rate / r.attitude, "o", "Attitude/rate"; r.velocity / r.position, "s", "Position/velocity"};
    for m = 1:2
        plot(min(marks{m, 1}, 8), overshoot(sqrt(marks{m, 1}) / 2), marks{m, 2}, LineWidth=1.8, MarkerSize=8, DisplayName=marks{m, 3})
    end
    xlabel("\Omega_i/\Omega_o (1)")
    ylabel("Overshoot (% of the step)")
    legend
    grid on
end

function percent = overshoot(zeta)
    percent = zeros(size(zeta));
    low = zeta < 1;
    percent(low) = 100 * exp(-pi * zeta(low) ./ sqrt(1 - zeta(low).^2));
end
