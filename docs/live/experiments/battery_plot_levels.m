function battery_plot_levels(time, theory, model, count)
%BATTERY_PLOT_LEVELS Voltage of the three levels over the time, theory as lines and about count points of the model as circles.
    few = unique(round(linspace(1, numel(time), count)));
    colors = lines(3);
    hold on
    for k = 1:3
        plot(time, theory(k, :), "-", Color=colors(k, :), LineWidth=1.5, DisplayName="Level " + (k - 1))
    end
    for k = 1:3
        plot(time(few), model(k, few), "o", Color=colors(k, :), MarkerSize=4, HandleVisibility="off")
    end
    hold off
    ylabel("Voltage V_{bus} (V)")
    legend(Location="eastoutside")
    grid on
    box on
end
