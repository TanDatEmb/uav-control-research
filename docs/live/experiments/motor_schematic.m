function motor_schematic()
%MOTOR_SCHEMATIC Figure 1 of docs/live/math_motor.m: circuit of the motor and torques on the shaft. Holds no values.
    clf
    ax = axes(Position=[0.02 0.02 0.96 0.96]);
    hold(ax, "on")
    line = @(x, y) plot(ax, x, y, "k-", LineWidth=1.3);
    put = @(x, y, text_) text(ax, x, y, text_, FontSize=12, HorizontalAlignment="center");
    circle = linspace(0, 2 * pi, 80);
    % circuit: source, winding, induced voltage
    line([1 1 2], [2.35 4 4])
    line(2 + (0:8) / 8 * 1.2, 4 + 0.18 * [0 1 -1 1 -1 1 -1 1 0])
    line([3.2 5 5], [4 4 2.75])
    line([5 5 1 1], [1.25 0 0 1.65])
    line([0.7 1.3], [2.35 2.35])
    line([0.85 1.15], [1.65 1.65])
    line(5 + 0.75 * cos(circle), 2 + 0.75 * sin(circle))
    put(0.35, 2, "d V")
    put(2.6, 4.5, "R")
    put(5, 2, "K \omega")
    quiver(ax, 3.6, 4.3, 0.8, 0, 0, "k", LineWidth=1.3, MaxHeadSize=0.8)
    put(4, 4.6, "i")
    % shaft with rotor and propeller
    line([5.75 9.2], [2 2])
    rectangle(ax, Position=[7 1.2 0.6 1.6], FaceColor=[0.85 0.88 0.92], LineWidth=1.3)
    put(7.3, 3.1, "J")
    line(9.2 + 0.1 * cos(circle), 3 + 0.95 * sin(circle))
    line(9.2 + 0.1 * cos(circle), 1 + 0.95 * sin(circle))
    put(6.4, 2.35, "Q_{motor}")
    put(8.4, 2.35, "Q_{prop}")
    put(9.2, 4.3, "\omega")
    axis(ax, "equal", "off")
    xlim(ax, [0 9.8])
    ylim(ax, [-0.3 5])
end
