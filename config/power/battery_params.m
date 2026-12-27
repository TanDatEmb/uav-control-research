function entries = battery_params()
%BATTERY_PARAMS Battery pack (one dictionary entry), L0: constant bus voltage (docs/PLANT_ARCHITECTURE.md 10.2, issue #61).
%   4S1P 5000 mAh, the hover test pack of the Holybro X500 V2. The cell values are read from level rint (L1) on, the
%   polarization values at thevenin (L2). Resistances and time constant are estimates, to be calibrated on hardware later.
%   ocv_cell_v: Chen and Rincon-Mora 2006, eq. (2) (polymer Li-ion, 850 mAh), at the breakpoints:
%   V_oc = -1.031 exp(-35 S) + 3.685 + 0.2156 S - 0.1178 S^2 + 0.3201 S^3, S = state of charge. It ends at 4.10 V per cell.
    soc = [0, 0.01, 0.02, 0.03, 0.05, 0.075, 0.1, 0.15, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1];
    entries.battery_params = struct( ...
        "level", struct("battery", power.BatteryModel.idealSource), ...
        "bus_voltage_v", power_params().power_params.bus_voltage_v, ...   % V, L0 only
        "cells_in_series", 4, ...
        "cells_in_parallel", 1, ...
        "cell_capacity_ah", 5.0, ...                      % A h
        "ocv_soc_breakpoints", soc, ...                   % 1
        "ocv_cell_v", -1.031 * exp(-35 * soc) + 3.685 + 0.2156 * soc - 0.1178 * soc.^2 + 0.3201 * soc.^3, ...   % V
        "ohmic_resistance_cell_ohm", 3.0e-3, ...          % ohm, estimate: 1 to 4 mOhm is typical for larger packs
        "wiring_resistance_ohm", 4.0e-3, ...              % ohm, estimate: leads and connector, whole pack
        "polarization_resistance_cell_ohm", 1.8e-3, ...   % ohm, estimate: 0.6 of the ohmic resistance
        "polarization_time_constant_s", 30, ...           % s, estimate: 25 to 33 s in the literature
        "initial_state_of_charge", 1);                    % 1
end
