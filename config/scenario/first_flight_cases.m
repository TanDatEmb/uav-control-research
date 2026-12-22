function cases = first_flight_cases()
%FIRST_FLIGHT_CASES The first-flight campaign: 9 cases for tools/run_campaign.m (issue #99, ADR-0006 D56, D57).
%   Not model data: tools/build_dictionary.m skips config/scenario/. One struct per case:
%     name            unique
%     kind            metric set of eval.caseMetrics: full_flight, attitude_step, hover
%     gates_of        name in the cases column of docs/requirements.csv whose limits apply ("" = none)
%     varies          name of the case it differs from in exactly one field ("" = none): run_campaign then checks that the
%                     difference moves the output
%     seed            reserved for the sensors of a later milestone (nothing is random yet)
%     duration_s      s
%     sequence        flight_sequence struct: starts disarmed on the ground, flies on the model; [] starts in the air at rest,
%                     level, with the rotors at the nominal hover speed, and runs through run_loop (the model has no air start)
%     position_loop   logical, air starts only: position hold at position_ned_m, else constant nominal hover thrust
%     position_ned_m  3x1 m, start of an air start
%     events          timeline, struct array: type "attitude" (setpoint attitude_rad from start_s on, a rotation vector from
%                     level, 3x1 rad) or "wrench" (force_frd_n, torque_frd_nm from start_s for duration_s)
%     settled_from_s  s, start of the window of late_deviation_m (hover only)
%     mass_factor, inertia_factor   true over nominal; the controllers keep the nominal values
%   mass_hover: predicted before the first run with an independent vertical model (PX4 Z loop with the default gains, motor
%   lags, 2 ms command delay): largest deviation 0.160 m at 1.45 s, inside 0.01 m from 7.85 s on. Limits 1.3 x that, rounded
%   up (the margin of #57): 0.21 m and 10.3 s. The same model gives the measured nominal 15 mm transient of #57.
%   The mass and inertia variants of the full flight use the limits of the nominal flight, no new ones.
    flight = scenario_first_flight().scenario_first_flight;
    trim = scenario_trim_hover().scenario_trim_hover;
    push = scenario_impulse().scenario_impulse;
    step = frames.degToRad(10);

    air = struct("name", "", "kind", "attitude_step", "gates_of", "", "varies", "", "seed", 1, "duration_s", 4, "sequence", [], ...
        "position_loop", false, "position_ned_m", trim.position_ned_m, "events", event(), "settled_from_s", NaN, ...
        "mass_factor", 1, "inertia_factor", 1);
    roll = with(air, "roll_step", "events", attitude(0.5, [step; 0; 0]));
    pitch = with(air, "pitch_step", "events", attitude(0.5, [0; step; 0]));
    yaw = with(air, "yaw_step", "events", attitude(0.5, [0; 0; step]), "duration_s", 12.5);
    hover = with(air, "trim_hover", "kind", "hover", "duration_s", trim.duration_s, "settled_from_s", 0);
    impulse = with(hover, "impulse", "duration_s", push.duration_s, "position_loop", true, "position_ned_m", push.position_ned_m, ...
        "events", wrench(push.impulse_start_s, push.impulse_duration_s, push.force_frd_n, push.torque_frd_nm), ...
        "settled_from_s", push.impulse_start_s + push.impulse_duration_s + 5);
    heavy = with(hover, "mass_hover", "duration_s", 20, "position_loop", true, "mass_factor", 1.1, "settled_from_s", 10.3);

    full = with(air, "full_flight", "kind", "full_flight", "duration_s", flight.duration_s, "sequence", flight);
    fullMass = with(full, "full_flight_mass_110", "mass_factor", 1.1, "varies", "full_flight", "gates_of", "full_flight");
    fullInertia = with(full, "full_flight_inertia_110", "inertia_factor", 1.1, "varies", "full_flight", "gates_of", "full_flight");
    cases = [roll, pitch, yaw, hover, impulse, heavy, full, fullMass, fullInertia];
end

function c = with(c, name, varargin)
    % A copy under a new name, with its own limits unless gates_of is given.
    c.name = name;
    c.gates_of = name;
    for k = 1:2:numel(varargin)
        c.(varargin{k}) = varargin{k + 1};
    end
end

function e = event()
    e = struct("type", {}, "start_s", {}, "duration_s", {}, "attitude_rad", {}, "force_frd_n", {}, "torque_frd_nm", {});
end

function e = attitude(start, rotation)
    e = struct("type", "attitude", "start_s", start, "duration_s", Inf, "attitude_rad", rotation, "force_frd_n", zeros(3, 1), ...
        "torque_frd_nm", zeros(3, 1));
end

function e = wrench(start, duration, force, torque)
    e = struct("type", "wrench", "start_s", start, "duration_s", duration, "attitude_rad", zeros(3, 1), "force_frd_n", force, ...
        "torque_frd_nm", torque);
end
