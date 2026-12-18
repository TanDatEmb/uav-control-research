function entries = scenario_default()
%SCENARIO_DEFAULT Example scenario for run_experiment (one dictionary entry): hover, level, at rest.
    entries.scenario_default = struct( ...
        "seed", 1, ...                      % reserved for the sensors of a later milestone
        "duration_s", 1, ...                % s, a multiple of the 0.25 ms step
        "initial_state", [0; 0; -10; 0; 0; 0; 1; 0; 0; 0; 0; 0; 0], ... % [pos NED m; vel m/s; q wxyz; rates rad/s]
        "force_body_N", [0; 0; -14.709975], ... % N, FRD, -m*g along +z for the placeholder mass 1.5 kg
        "torque_body_Nm", [0; 0; 0]);       % N*m, FRD
end
