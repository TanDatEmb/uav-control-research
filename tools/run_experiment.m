function result = run_experiment(config)
%RUN_EXPERIMENT Run one scenario of the rigid-body plant at 0.25 ms (ADR-0001 D6).
%   result = run_experiment(config) steps plant.rk4Step from config.initial_state under a body force and
%   torque held constant, with the vehicle parameters of config/vehicle/rigid_body_params.m, and returns
%       time_s  1 x (n+1)   s
%       state   13 x (n+1)  [pos(3); vel(3); q(4); rates(3)] per plant.rigidBodyDerivative (NED, FRD)
%       config  the input
%   It writes no file and uses no random number: the truth is the same for any seed.
%   config has: seed (1 to 2^32-1, reserved for the sensors of a later milestone), duration_s,
%   initial_state (13x1, unit quaternion), force_body_N (3x1), torque_body_Nm (3x1) and optionally
%   step_s (default 0.25 ms) and ground_contact (logical scalar, default false: add the spring-damper
%   ground of config/vehicle/ground_contact_params.m, evaluated at every RK4 stage). duration_s must be
%   a multiple of the step.
%   Example, from the repo root:
%       matlab -batch "r = run_experiment(scenario_default().scenario_default)"

    defaultStep = 0.25e-3;   % s, plant base step (ADR-0001 D6)
    validate(config);
    dt = defaultStep;
    if isfield(config, "step_s")
        dt = config.step_s;
    end
    steps = config.duration_s / dt;
    n = round(steps);
    maxSteps = 1e7;   % 13 doubles per step: 1 GB of state at the limit
    if n < 1 || abs(steps - n) > 16 * eps(n)   % n < 1: a duration below one step, also after underflow to 0
        error("run_experiment:config", "config.duration_s must be a multiple of the step (%g s), at least one step.", dt);
    end
    if n > maxSteps
        error("run_experiment:config", "config.duration_s / step_s must not exceed %g steps.", maxSteps);
    end

    root = fileparts(fileparts(mfilename("fullpath")));
    originalPath = path;
    restorePath = onCleanup(@() path(originalPath));
    addpath(fullfile(root, "src"), fullfile(root, "config", "vehicle"));
    params = rigid_body_params().rigid_body_params;
    useContact = isfield(config, "ground_contact") && config.ground_contact;
    if useContact
        contact = ground_contact_params().ground_contact_params;
    end

    state = zeros(13, n + 1);
    state(:, 1) = config.initial_state;
    x = config.initial_state;
    for k = 1:n
        if useContact
            x = plant.rk4Step(x, config.force_body_N, config.torque_body_Nm, dt, params, contact);
        else
            x = plant.rk4Step(x, config.force_body_N, config.torque_body_Nm, dt, params);
        end
        state(:, k + 1) = x;
    end
    result = struct("time_s", (0:n) * dt, "state", state, "config", config);
end

function validate(config)
    if ~isstruct(config) || ~isscalar(config)
        error("run_experiment:config", "config must be a scalar struct.");
    end
    required = ["duration_s", "initial_state", "force_body_N", "torque_body_Nm"];
    unknown = setdiff(string(fieldnames(config)), ["seed", "step_s", "ground_contact", required]);
    if ~isempty(unknown)   % a misspelled override must not run silently
        error("run_experiment:config", "Unknown config field '%s'.", unknown(1));
    end
    % Seed 0 is excluded: mt19937ar gives it the same stream as 5489.
    if ~isfield(config, "seed") || ~isFiniteDouble(config.seed, 1) || config.seed < 1 ...
            || config.seed ~= floor(config.seed) || config.seed >= 2^32
        error("run_experiment:seed", "config.seed must be an integer in [1, 2^32).");
    end
    sizes = struct("duration_s", 1, "initial_state", 13, "force_body_N", 3, "torque_body_Nm", 3, "step_s", 1);
    names = required;
    if isfield(config, "step_s")
        names(end+1) = "step_s";
    end
    for name = names
        if ~isfield(config, name) || ~isFiniteDouble(config.(name), sizes.(name))
            error("run_experiment:config", "config.%s must be a finite real double %dx1.", name, sizes.(name));
        end
    end
    if isfield(config, "ground_contact") && ~(islogical(config.ground_contact) && isscalar(config.ground_contact))
        error("run_experiment:config", "config.ground_contact must be a logical scalar.");
    end
    if config.duration_s <= 0
        error("run_experiment:config", "config.duration_s must be positive.");
    end
    if abs(norm(config.initial_state(7:10)) - 1) > 1e-6   % same bound as plant.rk4Step, reported before any work
        error("run_experiment:config", "config.initial_state(7:10) must be a unit quaternion.");
    end
    if isfield(config, "step_s") && config.step_s <= 0
        error("run_experiment:config", "config.step_s must be positive.");
    end
end

function tf = isFiniteDouble(value, count)
    tf = isa(value, "double") && ~issparse(value) && isreal(value) && numel(value) == count ...
        && (count == 1 || iscolumn(value)) && all(isfinite(value));
end
