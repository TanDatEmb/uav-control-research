function mission = mission_tilt_pulses()
%MISSION_TILT_PULSES Roll, pitch and both together with position control open: the attitude and rate loops alone (issue #371).
%   mission = mission_tilt_pulses() returns the fields of config/scenario/mission_step_responses.m; about 1.5 min. No segment is
%   measured by itself: the pulses are the input for an average response over the flight.
%   Each group has three pulses of the durations T, 2 T, T and the signs +, -, +, then a hold at the start; small ones come first.
%   They cancel the speed and the way only roughly, because the thrust carries the nominal weight at the commanded tilt, not
%   on the way through level: a point mass with a slow attitude loop rises 1.1 m in the largest group.
%   All commands are raw steps at fixed times. A controller without an attitude setpoint cannot fly this mission.
    home = {"position_m", [0; 0; -10]};
    roll = [1; 0; 0];
    pitch = [0; 1; 0];
    single = {5, 0.2; -10, 0.5; 20, 0.8; -30, 0.3};   % tilt in deg, T in s; the sign alternates: the groups push to both sides
    both = {-7, 0.5; 14, 0.8};                         % about roll and pitch at once
    tilts = [pulses(roll, single, home), pulses(pitch, single, home), pulses(roll + pitch, both, home)];
    mission = flight_timeline([{16}, home], tilts{:}, {8, "position_m", [0; 0; -5]}, ...
        {15, "position_m", [0; 0; NaN], "velocity_m_s", [NaN; NaN; 0.7]});   % land
end

function list = pulses(axes, sizes, home)
    % Per row of sizes three pulses and a hold.
    list = {};
    for i = 1:height(sizes)
        tilt = axes * frames.degToRad(sizes{i, 1});
        lift = {"thrust", liftAt(norm(tilt))};
        duration = sizes{i, 2};
        list = [list, {[{duration, "attitude_rad", tilt}, lift], [{2 * duration, "attitude_rad", -tilt}, lift], ...
            [{duration, "attitude_rad", tilt}, lift], [{4}, home]}]; %#ok<AGROW>
    end
end

function thrust = liftAt(tilt_rad)
    % Normalised thrust that carries the nominal weight at this tilt: T = m g / (4 cos tilt) = k_F w^2 per rotor, the command
    % x of the speed range, and the thrust curve f x^2 + (1 - f) x with f = THR_MDL_FAC, as in tools/case_config.m.
    vehicle = rigid_body_params().rigid_body_params;
    f = x500_corrected().x500_corrected.THR_MDL_FAC;
    speed = sqrt(vehicle.mass_kg * vehicle.gravity_m_s2 / (4 * cos(tilt_rad)) / vehicle.motor_thrust_coeff_n_s2);
    x = (speed - vehicle.motor_speed_min_rad_s) / (vehicle.motor_speed_max_rad_s - vehicle.motor_speed_min_rad_s);
    thrust = f * x ^ 2 + (1 - f) * x;
end
