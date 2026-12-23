function entries = power_params()
%POWER_PARAMS L0 PowerBus constant (one dictionary entry, ADR-0005 D35): the bus voltage at the ESCs.
%   A constant until the battery (#61); read by ESC governor and motor dcMotor (#86). Read by models.loopSetup (issue #56, Owner Q5).
    entries.power_params = struct( ...
        "bus_voltage_v", 14.8);   % V
end
