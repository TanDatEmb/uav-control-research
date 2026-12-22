function m = flightMetrics(cfg, log, landed_time_s, landed, contact, motor)
%FLIGHTMETRICS Metrics of a full first flight: position steps, touchdown and motor commands (issues #57, #99).
%   m = eval.flightMetrics(cfg, log, landed_time_s, landed, contact, motor) takes the run_loop cfg with its flight_sequence
%   (config/scenario_first_flight.m: 2nd phase a step north, 3rd phase a step up), the run_loop or run_flight log, the land
%   detector flag (Kx1 logical at landed_time_s, s), the ground contact and the motor parameters (config/vehicle/). Fields:
%     xy_error_pct, z_error_pct                   steady-state error of the steps, percent of the step
%     xy_final_m, xy_settle_s, xy_overshoot_pct   step north, eval.stepMetrics
%     z_final_m, z_settle_s, z_overshoot_pct      step up, eval.stepMetrics
%     contact_s, contact_vz_m_s, landed_after_s   eval.touchdownMetrics
%     hold_min, hold_max, saturated_pct           eval.saturationMetrics, commands normalised over the motor speed range; a
%                                                 hold is the last 2 s of a position phase (the steady-state window)
%     end_s                                       last time of the log, s, rounded to 1 ns (Simulink times differ from k dt by rounding)
    hold_s = 2;
    sc = cfg.flight_sequence;
    home = cfg.initial_state(1:3);
    t = log.time_s;
    north = eval.stepMetrics(t, log.state(:, 1) - home(1) - sc.offset_m(1, 1), sc.phase_end_s(1), sc.phase_end_s(2));
    up = eval.stepMetrics(t, home(3) + sc.offset_m(3, 2) - log.state(:, 3), sc.phase_end_s(2), sc.phase_end_s(3));
    down = eval.touchdownMetrics(t, log.state, contact, sc.phase_end_s(1), landed_time_s, landed);
    command = (log.motor_cmd_rad_s - motor.SIM_GZ_EC_MIN) / (motor.SIM_GZ_EC_MAX - motor.SIM_GZ_EC_MIN);
    takeoff = landed_time_s(find(~landed, 1));   % in flight from takeoff detected to the first contact
    hold = false(size(t));
    for finish = sc.phase_end_s
        hold = hold | (t >= finish - hold_s & t < finish);
    end
    motors = eval.saturationMetrics(command, t >= takeoff & t < down.contact_s, hold);
    step = sc.offset_m(:, 2) - sc.offset_m(:, 1);   % m NED, 2nd phase
    rise = sc.offset_m(3, 2) - sc.offset_m(3, 3);    % m up, 3rd phase
    m = struct("xy_error_pct", 100 * abs(north.steady_state / step(1) - 1), "z_error_pct", 100 * abs(up.steady_state / rise - 1), ...
        "xy_final_m", north.steady_state, "xy_settle_s", north.settle_s, "xy_overshoot_pct", north.overshoot_pct, ...
        "z_final_m", up.steady_state, "z_settle_s", up.settle_s, "z_overshoot_pct", up.overshoot_pct, ...
        "contact_s", down.contact_s, "contact_vz_m_s", down.contact_vz_m_s, "landed_after_s", down.landed_after_s, ...
        "hold_min", motors.hold_min, "hold_max", motors.hold_max, "saturated_pct", motors.saturated_pct, "end_s", round(t(end), 9));
end
