function mission = mission_turns()
%MISSION_TURNS A flight with two large heading changes in smoothed segments: 90 deg to the right, then half a turn to the left (issue #360).
%   mission = mission_turns() returns the fields of config/scenario/mission_step_responses.m. The heading goes through ctrl.gotoStep,
%   within MPC_YAWRAUTO_MAX and MPC_YAWRAUTO_ACC, while the vehicle holds its place 3 m above the start. With the PX4 values
%   the turns take about 4.2 s and 6 s.
%   The half turn is 179.9 deg: at 180 deg the last bit of the heading would choose the direction. It starts from
%   the setpoint at 90 deg, because the segment before is smoothed too; after a direct segment it would start at the vehicle.
%   Fly it: cfg from mission_config(mission_turns()), then run_loop(cfg) or run_flight(cfg).
    hold = [0; 0; -3];                                % m NED from home
    right = frames.degToRad(90);
    left = frames.degToRad(90 - 179.9);
    mission.arm_time_s = 0.5;   % s
    mission.duration_s = 46;    % s
    mission.seed = 1;
    mission.segments = [ ...
        segment(0, "position_m", hold), ...                                                   % take off
        segment(10, "position_m", hold, "yaw_rad", right, "shaped", true), ...                % turn right
        segment(22, "position_m", hold, "yaw_rad", left, "shaped", true), ...                 % turn left
        segment(34, "position_m", [0; 0; NaN], "velocity_m_s", [NaN; NaN; 0.7], "yaw_rad", left)];   % land at MPC_LAND_SPEED
end

function s = segment(start, varargin)
    s = struct("start_s", start, "position_m", NaN(3, 1), "velocity_m_s", NaN(3, 1), "acceleration_m_s2", NaN(3, 1), ...
        "yaw_rad", 0, "origin", "home", "shaped", false, "attitude_rad", NaN(3, 1), "thrust", NaN, "measure", 0);
    for k = 1:2:numel(varargin)
        s.(varargin{k}) = varargin{k + 1};
    end
end
