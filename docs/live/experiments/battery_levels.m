function voltage = battery_levels(p, current, dt)
%BATTERY_LEVELS Voltage (3xN, V) of the battery of the program at levels 0, 1 and 2 for a current (1xN, A) held over steps of dt (s).
%   Row k is level k-1; p from battery_data.
    levels = [power.BatteryModel.idealSource, power.BatteryModel.rint, power.BatteryModel.thevenin];
    voltage = zeros(3, numel(current));
    for k = 1:3
        b = p.battery_params;
        b.level.battery = levels(k);
        s = power.batteryStepInit(b);
        for n = 1:numel(current)
            [bus, ~, s] = power.batteryStep(current(n), s, b, dt);
            voltage(k, n) = bus.bus_voltage_v;
        end
    end
end
