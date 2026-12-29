function mission = mission_step_responses()
%MISSION_STEP_RESPONSES A flight in segments: position, velocity, attitude and acceleration steps between holds (issue #319).
%   mission = mission_step_responses() returns arm_time_s, duration_s, seed (reserved for the sensors) and segments, the
%   struct array of ctrl.missionTable (fields and rules there) plus
%     measure   axis whose step response eval.missionMetrics reads: 1 to 3 = x, y, z, or roll, pitch, yaw in an attitude
%               segment; 4 = heading outside an attitude segment; a row vector for several axes; 0 = none
%   To fly another mission copy this file and change the lines; each names only what differs from segment().
%   Attitude and acceleration segments come in pairs, the second one brakes, so the holds start at a low speed.
%   Fly it: cfg from mission_config(mission_step_responses()), then run_loop(cfg).
    tilt = frames.degToRad(10);
    % Normalised thrust that carries the weight at 10 deg tilt, so the height stays: T = m g / cos(10 deg) with the motor and
    % thrust curve of x500_corrected (tools/case_config.m gives 0.5963 at level).
    lift = 0.6054;
    mission.arm_time_s = 0.5;   % s
    mission.duration_s = 95;    % s
    mission.seed = 1;
    mission.segments = [ ...
        segment(0, "position_m", [0; 0; -5]), ...                                                % take off to 5 m
        segment(15, "position_m", [1; 0; -5], "measure", 1), ...                                 % step 1 m north
        segment(25, "position_m", [NaN; NaN; -5], "velocity_m_s", [0; 1; NaN], "measure", 2), ... % step 1 m/s east
        segment(33, "position_m", zeros(3, 1), "origin", "here"), ...                            % hold where it is
        segment(41, "attitude_rad", [tilt; 0; 0], "thrust", lift, "measure", 1), ...              % roll step, 10 deg
        segment(44, "attitude_rad", [-tilt; 0; 0], "thrust", lift), ...                           % brake
        segment(47, "position_m", zeros(3, 1), "origin", "here"), ...                            % back to position control
        segment(55, "position_m", [NaN; NaN; -5], "acceleration_m_s2", [1; 0; NaN], "measure", 1), ... % step 1 m/s^2 north
        segment(58, "position_m", [NaN; NaN; -5], "acceleration_m_s2", [-1; 0; NaN]), ...         % brake
        segment(61, "position_m", [0; 0; -5], "origin", "home", "shaped", true), ...              % home, smoothed
        segment(80, "position_m", [0; 0; NaN], "velocity_m_s", [NaN; NaN; 0.7])];                 % land at MPC_LAND_SPEED
end

function s = segment(start, varargin)
    s = struct("start_s", start, "position_m", NaN(3, 1), "velocity_m_s", NaN(3, 1), "acceleration_m_s2", NaN(3, 1), ...
        "yaw_rad", 0, "origin", "home", "shaped", false, "attitude_rad", NaN(3, 1), "thrust", NaN, "measure", 0);
    for k = 1:2:numel(varargin)
        s.(varargin{k}) = varargin{k + 1};
    end
end
