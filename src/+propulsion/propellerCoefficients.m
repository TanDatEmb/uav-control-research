function [thrust_coeff, power_coeff, in_range] = propellerCoefficients(advance_ratio, advance_ratio_table, thrust_coeff_table, power_coeff_table)
%PROPELLERCOEFFICIENTS Thrust and power coefficients kT(J), kP(J) from measured tables (issue #155).
%   [thrust_coeff, power_coeff, in_range] = propulsion.propellerCoefficients(advance_ratio, advance_ratio_table, ...
%                                                                            thrust_coeff_table, power_coeff_table)
%     advance_ratio        J, from propulsion.advanceRatio
%     advance_ratio_table  Nx1, N >= 2, strictly increasing
%                          (measured data starts at J = 0: add rows for J < 0, or every descent is out of range)
%     thrust_coeff_table, power_coeff_table  Nx1, propeller convention (n in rev/s, see propulsion.propellerThrustTorque)
%   Linear between the rows. Outside the table the end row is held and in_range is false (when it is wired in:
%   propeller_model_valid = false). Code generation compatible; the caller checks the tables. Not wired in yet.
    n = numel(advance_ratio_table);
    in_range = advance_ratio >= advance_ratio_table(1) && advance_ratio <= advance_ratio_table(n);
    J = advance_ratio;   % a NaN stays NaN
    if J < advance_ratio_table(1)
        J = advance_ratio_table(1);
    elseif J > advance_ratio_table(n)
        J = advance_ratio_table(n);
    end
    row = 1;
    for k = 2:n - 1
        if J >= advance_ratio_table(k)
            row = k;
        end
    end
    u = (J - advance_ratio_table(row)) / (advance_ratio_table(row + 1) - advance_ratio_table(row));
    thrust_coeff = (1 - u) * thrust_coeff_table(row) + u * thrust_coeff_table(row + 1);
    power_coeff = (1 - u) * power_coeff_table(row) + u * power_coeff_table(row + 1);
end
