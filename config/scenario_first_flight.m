function entries = scenario_first_flight()
%SCENARIO_FIRST_FLIGHT First flight (issue #55, one dictionary entry): arm on the ground, take off to 2.5 m, hold,
%   2 m north, hold, 0.5 m up, hold, land at MPC_LAND_SPEED, disarm. Read by ctrl.flightSequencer.
    entries.scenario_first_flight = struct( ...
        "seed", 1, ...                  % reserved for the sensors of a later milestone
        "duration_s", 45, ...           % s
        "arm_time_s", 0.5, ...          % s
        "phase_end_s", [15 25 32], ...  % s, end of each position phase; landing from the last one
        "offset_m", [0 2 2; 0 0 0; -2.5 -2.5 -3], ... % m NED from home, one column per position phase
        "land_speed", 0.7);             % m/s down, = MPC_LAND_SPEED (Owner decision B-3 on #55)
end
