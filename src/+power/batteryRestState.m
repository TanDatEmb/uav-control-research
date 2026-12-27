function s = batteryRestState(initial_state_of_charge)
%BATTERYRESTSTATE State of power.batteryStep for a rested pack (issue #276).
%   s = power.batteryRestState(initial_state_of_charge), 0 to 1: state_of_charge (1), polarization_voltage_v (V, pack, 0 at rest),
%   temperature_degc (degC, held at 25). power.batteryStepInit checks the parameters and calls this function; the model block
%   battery calls it alone. Code generation compatible.
    s = struct("state_of_charge", initial_state_of_charge, "polarization_voltage_v", 0, "temperature_degc", 25);
end
