function s = batteryStepInit(p_battery)
%BATTERYSTEPINIT Check the battery parameters and give the state at t = 0: a rested pack (issue #61).
%   s = power.batteryStepInit(p_battery)
%     p_battery  battery_params (config/power/battery_params.m)
%     s          state_of_charge (1), polarization_voltage_v (V, pack, 0 at rest), temperature_degc (degC, held at 25)
%   Runs at setup, once: power.batteryStep does not check the parameters again. Error id: power:params.
    if ~isa(p_battery.level.battery, "power.BatteryModel") || ~isscalar(p_battery.level.battery)
        error("power:params", "level.battery must be a power.BatteryModel member.");
    end
    for name = ["cells_in_series", "cells_in_parallel"]
        value = p_battery.(name);
        if ~isFiniteScalar(value) || value < 1 || value ~= floor(value)
            error("power:params", "%s must be an integer >= 1.", name);
        end
    end
    for name = ["bus_voltage_v", "cell_capacity_ah", "polarization_time_constant_s"]
        if ~isFiniteScalar(p_battery.(name)) || p_battery.(name) <= 0
            error("power:params", "%s must be a finite real double scalar > 0.", name);
        end
    end
    for name = ["ohmic_resistance_cell_ohm", "wiring_resistance_ohm", "polarization_resistance_cell_ohm"]
        if ~isFiniteScalar(p_battery.(name)) || p_battery.(name) < 0
            error("power:params", "%s must be a finite real double scalar >= 0.", name);
        end
    end
    if ~isFiniteScalar(p_battery.initial_state_of_charge) || p_battery.initial_state_of_charge < 0 ...
            || p_battery.initial_state_of_charge > 1
        error("power:params", "initial_state_of_charge must be from 0 to 1.");
    end
    soc = p_battery.ocv_soc_breakpoints;
    ocv = p_battery.ocv_cell_v;
    if ~isa(soc, "double") || ~isa(ocv, "double") || ~isreal(soc) || ~isreal(ocv) || ~isrow(soc) || numel(soc) < 2 ...
            || ~isequal(size(soc), size(ocv)) || ~all(isfinite([soc, ocv])) || any(diff(soc) <= 0) || any(diff(ocv) <= 0) ...
            || soc(1) ~= 0 || soc(end) ~= 1 || ocv(1) <= 0
        error("power:params", "The OCV table needs two rising rows of the same length, charge from 0 to 1, voltage > 0.");
    end
    s = struct("state_of_charge", p_battery.initial_state_of_charge, "polarization_voltage_v", 0, "temperature_degc", 25);
end

function ok = isFiniteScalar(value)
    ok = isa(value, "double") && isreal(value) && isscalar(value) && isfinite(value);
end
