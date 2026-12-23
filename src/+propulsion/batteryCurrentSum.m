function battery_current_total_a = batteryCurrentSum(battery_current_a, p_rotor)
%BATTERYCURRENTSUM Current that the rotors draw from the battery (issue #61, docs/PLANT_ARCHITECTURE.md 10.3).
%   battery_current_total_a = propulsion.batteryCurrentSum(battery_current_a, p_rotor)
%     battery_current_a        12x1 A, RotorTelemetry field, discharge positive, NaN after rotor N = numel(p_rotor)
%     battery_current_total_a  A, sum of slots 1 to N: the NaN of an unused slot never enters, the NaN of a real rotor shows
%   Code generation compatible. Model block battery_current_sum (ADR-0006 D76).
    battery_current_total_a = 0;
    for i = 1:numel(p_rotor)
        battery_current_total_a = battery_current_total_a + battery_current_a(i);
    end
end
