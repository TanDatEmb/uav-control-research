function battery_cell(p)
%BATTERY_CELL Figure 1 of docs/live/math_battery.m: voltage of a cell without load over the state of charge; p from battery_data.
    b = p.battery_params;
    clf
    plot(b.ocv_soc_breakpoints, b.ocv_cell_v, "-", b.ocv_soc_breakpoints, b.ocv_cell_v, ".", LineWidth=1.5, MarkerSize=14)
    xlabel("State of charge S (1)")
    ylabel("Cell without load V_{oc}(S) (V)")
    grid on
end
