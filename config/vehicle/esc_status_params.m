function entries = esc_status_params()
%ESC_STATUS_PARAMS Telemetry of the ESCs, PX4 topic esc_status (one dictionary entry, issue #343).
%   Period: 50 Hz, the default ESC_TELEM_RATE of ArduPilot AP_Periph for DroneCAN ESCs (AM32: TELEM_RATE 25 Hz); PX4 sets
%   no rate, it publishes when a message arrives.
%   Delay: time on the bus. esc.Status is 14 bytes, 3 CAN frames, at most 0.43 ms at 1 Mbit/s; four ESCs 1.7 ms, rounded up.
%   Driver and scheduling time are not in it.
    entries.esc_status_params = struct( ...
        "level", struct("esc_status", propulsion.EscStatusModel.can), ...
        "esc_status_period_s", 0.02, ...
        "esc_status_delay_s", 0.002);
end
