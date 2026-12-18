function entries = scenario_default()
%SCENARIO_DEFAULT Example scenario for run_experiment (one dictionary entry).
    entries.scenario_default = struct( ...
        "seed", 1, ...              % seed of the measurement noise
        "duration_s", 1, ...        % s, a multiple of the 1 ms step
        "time_constant_s", 0.5, ... % s, plant time constant
        "initial_state", 1, ...     % stub state, no physical unit
        "noise_std", 0.01);         % same unit as the state
end
