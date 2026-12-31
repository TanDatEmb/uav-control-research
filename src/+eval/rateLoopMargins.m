function [m, response] = rateLoopMargins(p, gains, frequency_hz)
%RATELOOPMARGINS Phase margin and crossover frequency of the body-rate loop at hover, per axis (issue #383).
%   [m, response] = eval.rateLoopMargins(p, gains, frequency_hz)
%     p             structural parameters of models.loopSetup
%     gains         k.gains of models.loopSetup: [p, ~, ~, k] = models.loopSetup(cfg); eval.rateLoopMargins(p, k.gains)
%     frequency_hz  optional, Nx1 ascending, above 0 and below half the rate of the loop (250 Hz): where response is given
%   m: 1x3 fields, order roll, pitch, yaw
%     crossover_hz        frequency where the loop gain is 1; with several, the one with the smallest phase margin; NaN if none
%                         from 0.02 Hz to half the rate of the loop
%     phase_margin_deg    phase left there before the loop oscillates, -180 to 180 deg; NaN if there is no crossover
%     phase_crossover_hz, gain_margin_db   where the phase is -180 deg, and the change of the gain in dB that makes the loop oscillate
%                         there (below 0: it has to fall); with several the one closest to 0 dB; NaN if none
%     exact               false if p has something that this model only approximates, see below
%   response: frequency_hz (Nx1) and loop (Nx3 complex), the open-loop gain with the sign of negative feedback (margin at -1).
%
%   The loop is the sampled one that the model runs, without a continuous approximation, z = exp(j 2 pi f p.dt1):
%     estimator   gyro low-pass (IMU_GYRO_CUTOFF, second order) on the rates, AlphaFilter (IMU_DGYRO_CUTOFF) on the angular acceleration
%     controller  K (P + I dt / (z - 1)) on the rate, K D on the acceleration, and for yaw the torque filter MC_YAW_TQ_CUTOFF
%     allocation  p.M, and the slope of the thrust curve and speed range of alloc.motorOutput at the hover speed
%     timing      one tick from allocator to ESC, the command held for a tick, and p.propulsion.command_delay_s
%     motor       first-order lag per plant step, thrust and torque proportional to the square of the speed
%     body        true inertia, hub positions, thrust axes and scales of p.rotor; with rotor_body momentum the rotor acceleration
%   MC_*RATE_FF is outside of the loop. An axis is opened at its torque setpoint while the two others stay closed.
%   Different time constants up and down switch within every oscillation, so no linear model is exact: their mean is used. With 12.5 and
%   25 ms the margins were within 2 deg of a simulation of the switching lag (exact is then false).
%   Not in the model: sensor noise, drag, ground effect, limits of the motors, the gyroscopic moment when the spins of the rotors do not
%   cancel, and the motor and propeller levels above gzLag and gzHover: the lag is then still time_constant_up_s and time_constant_down_s,
%   for which the dcMotor is only designed at hover, the propeller that of gzHover, and exact is false.
%   Error ids: eval:input, eval:hover (no level hover inside the speed range).
%   Doc: docs/live/math_control.m#rate_control
    if ~isstruct(p) || ~isscalar(p) || ~all(isfield(p, ["dt0", "dt1", "steps_per_tick", "M", "alloc", "rotor", "propulsion", ...
            "mass_properties", "vehicle", "gyro_filter_on"])) || ~isstruct(gains) || ~isscalar(gains) || ~isfield(gains, "MC_ROLLRATE_P")
        error("eval:input", "p and gains must come from models.loopSetup (p and k.gains).");
    end
    nyquist = 0.5 / p.dt1;
    grid = logspace(log10(0.02), log10(0.999 * nyquist), 1500)';
    if nargin < 3, frequency_hz = grid; end
    if ~isa(frequency_hz, "double") || ~isreal(frequency_hz) || ~iscolumn(frequency_hz) || isempty(frequency_hz) || ~all(isfinite(frequency_hz)) ...
            || any(diff(frequency_hz) <= 0) || frequency_hz(1) <= 0 || frequency_hz(end) >= nyquist
        error("eval:input", "frequency_hz must be Nx1, ascending, above 0 and below %g Hz.", nyquist);
    end
    vehicle = vehicleModel(p);
    onGrid = openLoop(grid, vehicle, p, gains);
    m = struct("crossover_hz", NaN(1, 3), "phase_margin_deg", NaN(1, 3), "phase_crossover_hz", NaN(1, 3), "gain_margin_db", NaN(1, 3), ...
        "exact", p.propulsion.level.motor == propulsion.MotorModel.gzLag && p.propulsion.level.propeller == propulsion.PropellerModel.gzHover ...
            && p.propulsion.time_constant_up_s == p.propulsion.time_constant_down_s);
    for axis = 1:3
        [m.crossover_hz(axis), m.phase_margin_deg(axis), m.phase_crossover_hz(axis), m.gain_margin_db(axis)] = ...
            eval.loopMargins(grid, onGrid(:, axis), @(f) column(openLoop(f, vehicle, p, gains), axis));
    end
    if nargout > 1
        response = struct("frequency_hz", frequency_hz, "loop", openLoop(frequency_hz, vehicle, p, gains));
    end
end

function v = vehicleModel(p)
    % One plant step of [rotor speeds; body rates; angular acceleration], deviations from hover, and the slope from torque setpoint to command.
    n = numel(p.rotor);
    pp = p.propulsion;
    axisFrd = [p.rotor.axis_frd];
    spin = [p.rotor.spin_dir];
    thrustCoeff = pp.motor_thrust_coeff_n_s2 * [p.rotor.thrust_scale];
    torqueCoeff = pp.rotor_moment_coeff_nm_s2 * [p.rotor.torque_scale];
    % wrench per square of the speed: rows Mx, My, Mz, Fz
    perSquare = [cross([p.rotor.position_frd_m], axisFrd) .* thrustCoeff - spin .* torqueCoeff .* axisFrd; axisFrd(3, :) .* thrustCoeff];
    if n ~= 4 || rcond(perSquare * perSquare') < eps
        error("eval:hover", "The loop needs four rotors that turn the vehicle about every axis.");
    end
    square = perSquare \ [0; 0; 0; -p.mass_properties.mass_kg * p.vehicle.gravity_m_s2];
    low = p.alloc.SIM_GZ_EC_MIN;
    span = p.alloc.SIM_GZ_EC_MAX - low;
    x = (sqrt(max(square, 0)) - low) / span;   % position in the speed range
    if ~all(x > 0 & x < 1) || ~all(sqrt(square') < pp.SIM_GZ_EC_MAX * [p.rotor.omega_max_scale])
        error("eval:hover", "No level hover inside the speed range of the motors.");
    end
    speed = sqrt(square);
    f = p.alloc.THR_MDL_FAC;
    v.command = span ./ (2 * f * x + 1 - f) .* p.M(:, 1:3);          % rad/s per normalised torque

    toAcceleration = p.mass_properties.inertia_kg_m2 \ (perSquare(1:3, :) .* (2 * speed'));    % rad/s^2 per rad/s
    fromRotorAcceleration = zeros(3, n);
    if pp.level.rotor_body == propulsion.RotorBodyModel.momentum
        fromRotorAcceleration = p.mass_properties.inertia_kg_m2 \ (-spin .* axisFrd * pp.motor.rotor_inertia_kg_m2);
    end
    tau = 0.5 * (pp.time_constant_up_s + pp.time_constant_down_s) * [p.rotor.time_constant_scale];
    keep = diag(exp(-p.dt0 ./ tau));
    % speed_next = keep speed + (1 - keep) command; the wrench of the new speed acts during the step
    next = [keep, eye(n) - keep];
    acceleration = toAcceleration * next + fromRotorAcceleration * (next - [eye(n), zeros(n)]) / p.dt0;
    v.A = [next(:, 1:n), zeros(n, 6); p.dt0 * acceleration(:, 1:n), eye(3), zeros(3); acceleration(:, 1:n), zeros(3, 6)];
    v.B = [next(:, n + 1:end); p.dt0 * acceleration(:, n + 1:end); acceleration(:, n + 1:end)];
    v.rates = n + (1:3);
    v.acceleration = n + (4:6);
end

function loop = openLoop(frequency_hz, v, p, gains)
    steps = p.steps_per_tick;
    delay = steps + round(p.propulsion.command_delay_s / p.dt0);   % plant steps from the allocator to the ESC
    tick = v.A ^ steps;
    held = cell(1, steps);
    for j = 1:steps
        held{j} = v.A ^ (steps - j) * v.B * v.command;
    end
    age = -floor(((0:steps - 1) - delay) / steps);        % ticks since the command of each plant step was made
    unit = eye(size(tick));
    loop = complex(zeros(numel(frequency_hz), 3));
    for i = 1:numel(frequency_hz)
        z = exp(2i * pi * frequency_hz(i) * p.dt1);
        input = complex(zeros(size(held{1})));
        for j = 1:steps
            input = input + held{j} * z ^ -age(j);
        end
        state = (z * unit - tick) \ input;
        [onRate, onAcceleration] = controller(z, p, gains);
        L = onRate .* state(v.rates, :) + onAcceleration .* state(v.acceleration, :);
        for axis = 1:3   % the other two axes closed; exactly 0 for an axis without gains
            others = setdiff(1:3, axis);
            loop(i, axis) = L(axis, axis) - L(axis, others) * ((eye(2) + L(others, others)) \ L(others, axis));
        end
    end
end

function [onRate, onAcceleration] = controller(z, p, g)
    % Minus the torque setpoint per rate and per angular acceleration, estimator filters included (ctrl.rateControl, estimator.truthToEstimate).
    dt = p.dt1;
    gyro = 1;
    accelerationFilter = 1;
    if p.gyro_filter_on
        if g.IMU_GYRO_CUTOFF > 0 && g.IMU_GYRO_CUTOFF < 0.5 / dt
            ohm = tan(pi * max(g.IMU_GYRO_CUTOFF * dt, 0.001));
            c = 1 + 2 * cos(pi / 4) * ohm + ohm ^ 2;
            gyro = ohm ^ 2 * (1 + 1 / z) ^ 2 / (c + 2 * (ohm ^ 2 - 1) / z + (1 - 2 * cos(pi / 4) * ohm + ohm ^ 2) / z ^ 2);
        end
        if g.IMU_DGYRO_CUTOFF > 0 && g.IMU_DGYRO_CUTOFF < 0.5 / dt
            accelerationFilter = alphaFilter(z, g.IMU_DGYRO_CUTOFF, dt);
        end
    end
    K = [g.MC_ROLLRATE_K; g.MC_PITCHRATE_K; g.MC_YAWRATE_K];
    if g.MC_YAW_TQ_CUTOFF > double(eps("single"))
        K = K .* [1; 1; alphaFilter(z, g.MC_YAW_TQ_CUTOFF, dt)];
    end
    P = [g.MC_ROLLRATE_P; g.MC_PITCHRATE_P; g.MC_YAWRATE_P];
    I = [g.MC_ROLLRATE_I; g.MC_PITCHRATE_I; g.MC_YAWRATE_I];
    I([g.MC_RR_INT_LIM; g.MC_PR_INT_LIM; g.MC_YR_INT_LIM] <= 0) = 0;   % a limit of 0 switches the integral off
    D = [g.MC_ROLLRATE_D; g.MC_PITCHRATE_D; g.MC_YAWRATE_D];
    onRate = K .* (P + I * dt / (z - 1)) * gyro;          % the torque takes the integral of the tick before
    onAcceleration = K .* D * accelerationFilter;
end

function F = alphaFilter(z, cutoff_hz, dt)
    alpha = dt / (1 / (2 * pi * cutoff_hz) + dt);
    F = alpha / (1 - (1 - alpha) / z);
end

function c = column(x, k)
    c = x(:, k);
end
