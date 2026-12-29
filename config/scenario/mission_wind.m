function mission = mission_wind()
%MISSION_WIND Hold, gust, turn, legs across, against and with the wind, and landing in it (issue #371).
%   mission = mission_wind() returns the fields of config/scenario/mission_step_responses.m; about 2 min.
%   Wind to the east, Beaufort 5 (9.35 m/s), with light turbulence: the level of MIL-F-8785C whose wind speed is closest to
%   it. One gust along the wind over 20 m, then 60 m at full size, starts with the third segment.
%   levels: with the default models the wind has no effect on the vehicle, because neither the rotors nor the body have drag.
%   This flight needs the dryden wind, the propeller with drag and the body drag. To compare with a flight in still air, fly
%   that one with the same propeller and body drag.
%   All commands are raw steps at fixed times. Needs src and config/env on the path.
    hold = {"position_m", [0; 0; -10]};
    move = @(north, east) {"position_m", [NaN; NaN; -10], "velocity_m_s", [north; east; NaN], "yaw_rad", frames.degToRad(90)};
    mission = flight_timeline( ...
        [{18}, hold], ...
        [{20}, hold], ...                                                                % hold in turbulence
        [{14}, hold], ...                                                                % gust
        [{10}, hold, {"yaw_rad", frames.degToRad(90), "measure", 4}], ...                % nose to where the wind goes
        [{8}, move(4, 0), {"measure", 1}], ...                                           % across
        [{8}, move(0, -4), {"measure", [1 2]}], ...                                      % against the wind
        [{8}, move(0, 4), {"measure", 2}], ...                                           % with the wind
        [{8}, move(-4, 0), {"measure", [1 2]}], ...
        [{12, "position_m", [0; 0; -5]}, {"yaw_rad", frames.degToRad(90)}], ...
        {16, "position_m", [0; 0; NaN], "velocity_m_s", [NaN; NaN; 0.7], "yaw_rad", frames.degToRad(90)});   % land
    mission.environment = env.windPreset(environment_params().environment_params, wind_presets().wind_presets, Beaufort = 5, ...
        Turbulence = env.TurbulenceLevel.light, Heading_rad = frames.degToRad(90), GustLength_m = 20, GustHold_m = 60, ...
        GustStart_s = mission.segments(3).start_s);
    mission.levels = struct("wind", env.WindModel.dryden, "propeller", propulsion.PropellerModel.gzFull, ...
        "body_aero", aero.BodyAeroModel.quadraticDrag);
end
