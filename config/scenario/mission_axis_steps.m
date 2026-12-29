function mission = mission_axis_steps()
%MISSION_AXIS_STEPS One axis at a time: x, y, z and heading, small steps to both sides, then a large one and back (issue #371).
%   mission = mission_axis_steps() returns the fields of config/scenario/mission_step_responses.m; about 5.5 min.
%   Per axis three pairs of small steps (1 m, 1 m, 0.5 m, 5 deg), uneven in time, for an average response with its spread, then
%   one pair of large steps (5 m, 5 m, 2 m, 90 deg), which reach the limits on purpose: tilt, climb and descent speed, and the
%   yaw torque of the motors. Fly it in still air.
%   All commands are raw steps at fixed times, so every controller gets the same ones. eval.missionMetrics reads all 32.
    hold = [0; 0; -5];   % m NED
    small = [1 0 -1 0 1 0];
    dwell_s = [9 8.6 10 9.4 8.8 10];   % s: settled within 6.2 s with the PX4 gains, then the 2 s that eval.stepMetrics averages
    size_small = [1, 1, -0.5, frames.degToRad(5)];   % x, y, z NED, heading
    size_large = [5, 5, -2, frames.degToRad(90)];
    steps = {};
    for axis = 1:4
        values = [small * size_small(axis), size_large(axis), 0];
        durations = [dwell_s, 10, 10];
        for k = 1:numel(values)
            offset = zeros(4, 1);
            offset(axis) = values(k);
            steps{end + 1} = {durations(k), "position_m", hold + offset(1:3), "yaw_rad", offset(4), "measure", axis}; %#ok<AGROW>
        end
    end
    mission = flight_timeline({14, "position_m", hold}, steps{:}, ...
        {15, "position_m", [0; 0; NaN], "velocity_m_s", [NaN; NaN; 0.7]});   % land
end
