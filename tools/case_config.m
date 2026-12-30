function cfg = case_config(c, motor_tilt_deg)
%CASE_CONFIG The run_flight cfg of a campaign case (issue #99).
%   cfg = case_config(c) takes one case of config/scenario/ (fields: config/scenario/first_flight_cases.m); tools/run_loop.m
%   takes the same cfg. Profile x500_corrected. Needs src, config/vehicle and config/profiles on the path.
%   cfg = case_config(c, motor_tilt_deg) (optional, one angle for all four motors, 0 to 5 deg, default 0) sets cfg.motor_tilt_deg and the hover thrust of the
%   flight that holds a setpoint: tilted motors lift less, T = m g / sum(cos(tilt)) per rotor (#361). Without it the cfg is as before.
%   Error id: run_campaign:cases (an event type or combination that cannot run, a tilt outside 0 to 5 deg).
    if nargin < 2, motor_tilt_deg = 0; end
    if ~(isa(motor_tilt_deg, "double") && isreal(motor_tilt_deg) && isscalar(motor_tilt_deg) && motor_tilt_deg >= 0 && motor_tilt_deg <= 5)
        error("run_campaign:cases", "motor_tilt_deg must be one angle from 0 to 5 deg.");   % NaN fails the comparisons
    end
    cfg = struct("duration_s", c.duration_s, "profile", "x500_corrected", "attitude_control", true, ...
        "mass_factor", c.mass_factor, "inertia_factor", c.inertia_factor, "seed", c.seed);
    vehicle = rigid_body_params().rigid_body_params;
    types = string([c.events.type]);   % 0x0 string without events
    if ~all(ismember(types, ["attitude", "position", "wrench"]))
        error("run_campaign:cases", "%s: unknown event type.", c.name);
    end
    wrenches = c.events(types == "wrench");
    if ~isempty(wrenches)
        cfg.external_wrench_events = rmfield(wrenches, ["type", "attitude_rad", "offset_ned_m"]);
    end
    tilts = c.events(types == "attitude");
    moves = c.events(types == "position");
    if any([tilts.duration_s, moves.duration_s] ~= Inf)
        error("run_campaign:cases", "%s: a setpoint holds until the next one, its duration_s must be Inf.", c.name);
    end
    if ~isempty(c.sequence)
        if ~isempty(tilts) || ~isempty(moves)
            error("run_campaign:cases", "%s: the setpoints come from the flight sequence, not from events.", c.name);
        end
        vehicle.mass_kg = c.mass_factor * vehicle.mass_kg;   % at rest on the ground at its true weight
        cfg.initial_state = plant.groundRestState(vehicle, ground_contact_params().ground_contact_params);
        cfg.thrust_sp = zeros(3, 1);
        if any(motor_tilt_deg ~= 0), cfg.motor_tilt_deg = motor_tilt_deg; end
        cfg.position_control = true;
        cfg.flight_sequence = c.sequence;
        return
    end
    cfg.initial_state = [c.position_ned_m; zeros(3, 1); 1; zeros(6, 1)];
    cfg.thrust_sp = [0; 0; -hoverThrust(vehicle, motor_tilt_deg .* ones(1, 4))];
    if any(motor_tilt_deg ~= 0), cfg.motor_tilt_deg = motor_tilt_deg; end
    cfg.position_control = c.position_loop;
    if c.position_loop
        if ~isempty(tilts)
            error("run_campaign:cases", "%s: with the position loop closed the attitude setpoint is not free.", c.name);
        end
        cfg.position_sp_times_s = [0, moves.start_s];
        cfg.position_sp = c.position_ned_m + [zeros(3, 1), moves.offset_ned_m];
    else
        if ~isempty(moves)
            error("run_campaign:cases", "%s: a position event needs the position loop.", c.name);
        end
        cfg.attitude_sp_times_s = [0, tilts.start_s];
        cfg.attitude_sp_q = [[1; 0; 0; 0], zeros(4, numel(tilts))];
        for k = 1:numel(tilts)
            cfg.attitude_sp_q(:, k + 1) = frames.quatFromRotationVector(tilts(k).attitude_rad);
        end
    end
end

function thrust = hoverThrust(vehicle, tilt_deg)
    % Normalised thrust that carries the nominal weight: T = m g / sum(cos(tilt)) = kF w^2 per rotor (m g / 4 upright), the command x of the speed range
    % SIM_GZ_EC_MIN..MAX, and the PX4 thrust model f x^2 + (1 - f) x with f = THR_MDL_FAC (as alloc.motorOutput inverts it).
    motor = motor_params().motor_params;
    f = x500_corrected().x500_corrected.THR_MDL_FAC;
    speed = sqrt(vehicle.mass_kg * vehicle.gravity_m_s2 / sum(cosd(tilt_deg)) / vehicle.motor_thrust_coeff_n_s2);
    x = (speed - motor.SIM_GZ_EC_MIN) / (motor.SIM_GZ_EC_MAX - motor.SIM_GZ_EC_MIN);
    thrust = f * x ^ 2 + (1 - f) * x;
end
