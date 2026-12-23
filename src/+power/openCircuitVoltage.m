function ocv_cell_v = openCircuitVoltage(state_of_charge, p_battery)
%OPENCIRCUITVOLTAGE Open-circuit voltage of one cell, linear interpolation in a table (issue #61).
%   ocv_cell_v = power.openCircuitVoltage(state_of_charge, p_battery)
%     state_of_charge  1, limited to the table range here (the battery state itself is not limited)
%     p_battery        ocv_soc_breakpoints (1xM, rising) and ocv_cell_v (1xM, V)
%   Exact at the breakpoints. A NaN input gives NaN. Code generation compatible.
    breakpoints = p_battery.ocv_soc_breakpoints;
    values = p_battery.ocv_cell_v;
    last = numel(breakpoints);
    ocv_cell_v = NaN;
    if state_of_charge >= breakpoints(last)
        ocv_cell_v = values(last);
    elseif state_of_charge <= breakpoints(1)
        ocv_cell_v = values(1);
    else
        for k = last-1:-1:1   % from the top: a flight spends most of its time at high charge
            if state_of_charge >= breakpoints(k)
                ocv_cell_v = values(k) + (values(k+1) - values(k)) ...
                    * ((state_of_charge - breakpoints(k)) / (breakpoints(k+1) - breakpoints(k)));
                return
            end
        end
    end
end
