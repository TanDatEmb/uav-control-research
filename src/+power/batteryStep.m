function [power_bus, state_of_charge, s] = batteryStep(current_a, s, p_battery, dt)
%BATTERYSTEP Bus voltage of the battery, one step (issue #61, docs/PLANT_ARCHITECTURE.md 10.1).
%   [power_bus, state_of_charge, s] = power.batteryStep(current_a, s, p_battery, dt)
%     current_a        A, pack current, discharge positive, constant over the step (propulsion.batteryCurrentSum of the
%                      previous step, ADR-0005 D34)
%     s                state of power.batteryStepInit
%     p_battery        battery_params (config/power/battery_params.m), checked by power.batteryStepInit
%     dt               s, step
%     power_bus        PowerBus bus: bus_voltage_v (V)
%     state_of_charge  1, at the start of the step, not limited (below 0 the pack is empty, the voltage stays at SOC 0)
%   The outputs use the state before the update. Levels, N_s cells in series and N_p in parallel:
%     idealSource  V = bus_voltage_v, the state is held
%     rint         V = N_s OCV(SOC) - R_pack I,  SOC+ = SOC - I dt / (3600 N_p Q_n),  R_pack = N_s / N_p R_0 + R_w
%     thevenin     V = N_s OCV(SOC) - R_pack I - U_1,  U_1+ = U_1 + (1 - exp(-dt / tau_1)) (N_s / N_p R_1 I - U_1)
%   Both updates are exact for a constant current. Not modelled: hysteresis, self-discharge, temperature (L3).
%   Code generation compatible. Model block battery (ADR-0006 D76). Error id: power:params.
%   Home:
%     order | 90
%     eq | V = N_s\,\mathrm{OCV}(\mathrm{SOC}) - R_{pack}\,I, \qquad R_{pack} = \frac{N_s}{N_p} R_0 + R_w
%     eq | \mathrm{SOC}^{+} = \mathrm{SOC} - \frac{I\,\Delta t}{3600\,N_p\,Q_n}
%     eq | U_1^{+} = U_1 + \left(1 - e^{-\Delta t/\tau_1}\right)\left(\frac{N_s}{N_p} R_1 I - U_1\right), \qquad V \leftarrow V - U_1
%     text | Levels: the ideal source holds the voltage; rint uses the first two equations; thevenin adds the last one. Both updates are exact for a constant current.
%     sym | N_s | cells in series | 1 | p.battery_params.cells_in_series
%     sym | N_p | cells in parallel | 1 | p.battery_params.cells_in_parallel
%     sym | Q_n | cell capacity | Ah | p.battery_params.cell_capacity_ah
%     sym | R_0 | ohmic resistance of a cell | ohm | p.battery_params.ohmic_resistance_cell_ohm
%     sym | R_w | wiring resistance | ohm | p.battery_params.wiring_resistance_ohm
%     sym | R_1 | polarisation resistance of a cell | ohm | p.battery_params.polarization_resistance_cell_ohm
%     sym | \tau_1 | polarisation time constant | s | p.battery_params.polarization_time_constant_s
%   Doc: docs/project_home.m#power_batteryStep
    state_of_charge = s.state_of_charge;
    if p_battery.level.battery == power.BatteryModel.idealSource   % if, not switch: faster on an enum at 4 kHz
        power_bus.bus_voltage_v = p_battery.bus_voltage_v;
        return
    end
    cellRatio = p_battery.cells_in_series / p_battery.cells_in_parallel;
    resistance = cellRatio * p_battery.ohmic_resistance_cell_ohm + p_battery.wiring_resistance_ohm;
    voltage = p_battery.cells_in_series * power.openCircuitVoltage(state_of_charge, p_battery) - resistance * current_a;
    if p_battery.level.battery == power.BatteryModel.thevenin
        voltage = voltage - s.polarization_voltage_v;
        settled = cellRatio * p_battery.polarization_resistance_cell_ohm * current_a;
        s.polarization_voltage_v = s.polarization_voltage_v ...
            - expm1(-dt / p_battery.polarization_time_constant_s) * (settled - s.polarization_voltage_v);
    elseif p_battery.level.battery ~= power.BatteryModel.rint
        error("power:params", "This battery level is not implemented.");
    end
    power_bus.bus_voltage_v = voltage;
    secondsPerHour = 3600;
    s.state_of_charge = state_of_charge ...
        - current_a * dt / (secondsPerHour * p_battery.cells_in_parallel * p_battery.cell_capacity_ah);
end
