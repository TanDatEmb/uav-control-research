function result = run_experiment(config)
%RUN_EXPERIMENT Run one scenario of the stub plant dx/dt = -x/tau (M0 placeholder).
%   result = run_experiment(config) steps the plant at 1 ms and returns a struct with
%   time_s, state (with seeded noise of config.noise_std) and config. It writes no file.
%   config has exactly: seed (1 to 2^32-1), duration_s, time_constant_s, initial_state, noise_std.
%   Example, from the repo root:
%       matlab -batch "r = run_experiment(scenario_default().scenario_default)"

    dt = 0.001;   % s, base step (ADR-0001 D6)
    validate(config, dt);
    n = round(config.duration_s / dt);
    state = zeros(n + 1, 1);
    state(1) = config.initial_state;
    h = -dt / config.time_constant_s;
    for k = 1:n
        state(k+1) = state(k) * (1 + h + h^2/2 + h^3/6 + h^4/24);   % plant: one ode4 step
    end
    noise = RandStream("mt19937ar", "Seed", config.seed);
    result = struct("time_s", (0:n)' * dt, ...
        "state", state + config.noise_std * randn(noise, n + 1, 1), ...
        "config", config);
end

function validate(config, dt)
    if ~isstruct(config) || ~isscalar(config)
        error("run_experiment:config", "config must be a scalar struct.");
    end
    numeric = ["duration_s", "time_constant_s", "initial_state", "noise_std"];
    unknown = setdiff(string(fieldnames(config)), ["seed", numeric]);
    if ~isempty(unknown)   % a misspelled override must not run silently
        error("run_experiment:config", "Unknown config field '%s'.", unknown(1));
    end
    % Seed 0 is excluded: mt19937ar gives it the same stream as 5489.
    if ~isfield(config, "seed") || ~isFiniteDouble(config.seed) || config.seed < 1 ...
            || config.seed ~= floor(config.seed) || config.seed >= 2^32
        error("run_experiment:seed", "config.seed must be an integer in [1, 2^32).");
    end
    for name = numeric
        if ~isfield(config, name) || ~isFiniteDouble(config.(name))
            error("run_experiment:config", "config.%s must be a finite double scalar.", name);
        end
    end
    steps = config.duration_s / dt;
    if config.duration_s <= 0 || abs(steps - round(steps)) > 16 * eps(max(1, steps))
        error("run_experiment:config", "config.duration_s must be a positive multiple of 1 ms.");
    end
    if config.time_constant_s < dt
        error("run_experiment:config", "config.time_constant_s must be at least 1 ms.");
    end
    if config.noise_std < 0
        error("run_experiment:config", "config.noise_std must not be negative.");
    end
end

function tf = isFiniteDouble(value)
    tf = isa(value, "double") && ~issparse(value) && isreal(value) && isscalar(value) ...
        && isfinite(value);
end
