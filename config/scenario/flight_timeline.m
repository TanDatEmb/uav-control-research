function mission = flight_timeline(varargin)
%FLIGHT_TIMELINE A flight in segments from a list of durations and setpoints (issue #371).
%   mission = flight_timeline({duration_s, name, value, ...}, ...) takes one cell per segment: how long it lasts (s, a multiple
%   of 20 ms) and only the fields of ctrl.missionTable or measure (eval.missionMetrics) that differ from "axis not controlled,
%   heading north, raw step, nothing measured". Returns arm_time_s 0.5, seed 1, duration_s and segments, as
%   config/scenario/mission_step_responses.m; the caller may add the optional fields of tools/mission_config.m.
%   Error id: flight_timeline:input (a duration, a field name).
    durations = cellfun(@(c) c{1}, varargin);
    ticks = durations / 0.02;
    if ~all(isfinite(ticks)) || any(ticks < 1 - 1e-6) || any(abs(ticks - round(ticks)) > 1e-6)
        error("flight_timeline:input", "every duration must be a positive multiple of 20 ms.");
    end
    starts = [0, cumsum(round(ticks))] / 50;   % s, from whole ticks: no rounding error adds up
    s = struct("start_s", 0, "position_m", NaN(3, 1), "velocity_m_s", NaN(3, 1), "acceleration_m_s2", NaN(3, 1), ...
        "yaw_rad", 0, "origin", "home", "shaped", false, "attitude_rad", NaN(3, 1), "thrust", NaN, "measure", 0);
    segments = repmat(s, 1, nargin);
    for i = 1:nargin
        segments(i).start_s = starts(i);
        if mod(numel(varargin{i}), 2) == 0
            error("flight_timeline:input", "segment %d: a duration, then names with values.", i);
        end
        for k = 2:2:numel(varargin{i})
            if ~isfield(s, varargin{i}{k})
                error("flight_timeline:input", "segment %d: no field %s.", i, string(varargin{i}{k}));
            end
            segments(i).(varargin{i}{k}) = varargin{i}{k + 1};
        end
    end
    mission = struct("arm_time_s", 0.5, "duration_s", starts(end), "seed", 1, "segments", segments);
end
