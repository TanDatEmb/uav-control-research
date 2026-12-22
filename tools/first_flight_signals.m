function signals = first_flight_signals(log)
%FIRST_FLIGHT_SIGNALS The baseline signals of a run_flight or run_loop log: truth pose and rates at 50 Hz (issue #99).
%   signals has time_s (s), position_ned_m (Nx3, m), attitude_q_wb (Nx4, wxyz) and body_rates_rad_s (Nx3, FRD).
    rows = 1:80:numel(log.time_s);   % 80 steps of 0.25 ms = 20 ms, the slowest rate group
    signals = struct("time_s", log.time_s(rows), "position_ned_m", log.state(rows, 1:3), ...
        "attitude_q_wb", log.state(rows, 7:10), "body_rates_rad_s", log.state(rows, 11:13));
end
