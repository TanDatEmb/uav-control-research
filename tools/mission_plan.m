function plan = mission_plan(mission)
%MISSION_PLAN A mission as the Mission page of the window Flight setup shows it: steps in plain units, and one wind (issue #416).
%   plan = mission_plan(mission): mission is the struct of tools/mission_config.m. tools/mission_from_plan.m goes back.
%   plan.steps   struct array, one per segment:
%     kind       "takeoff" (straight up to a height; always and only the first step), "goto" (place), "speed" (velocity north and east at a height), "land" (sink over a place), "tilt" (attitude and
%                thrust) or "kept" (a segment the page does not edit, as an acceleration or a place from where the vehicle is)
%     duration_s, north_m, east_m, height_m (up, from home), nose_deg (from north, clockwise), smooth (limited acceleration and jerk),
%     north_m_s, east_m_s, sink_m_s, roll_deg, pitch_deg, thrust (0 to 1): 0 where the kind does not use it
%     from       index of the segment it came from, 0 for a new step
%   plan.wind    on, beaufort (0 to 7), towards_deg (where the air goes, from north), turbulence ("none", "light", "moderate",
%                "severe"), gust, gust_start_s, gust_length_m, gust_hold_m (-1: it stays), kept (true: the wind of the mission is none
%                that env.windPreset makes; the page shows it and keeps it)
    segments = mission.segments;
    ends = [segments(2:end).start_s, mission.duration_s];
    steps = repmat(blank(), 1, numel(segments));
    for i = 1:numel(segments), steps(i) = step(segments(i), ends(i) - segments(i).start_s, i); end
    if steps(1).kind == "goto" && ~steps(1).smooth, steps(1).kind = "takeoff"; end   % the controller takes off to the first place by itself (ctrl.takeoffStep)
    plan = struct("steps", steps, "wind", windPlan(mission));
end

function s = blank()
    s = struct("kind", "kept", "duration_s", 0, "north_m", 0, "east_m", 0, "height_m", 0, "nose_deg", 0, "smooth", false, ...
        "north_m_s", 0, "east_m_s", 0, "sink_m_s", 0, "roll_deg", 0, "pitch_deg", 0, "thrust", 0, "from", 0);
end

function s = step(g, duration, i)
    s = blank();
    s.from = i;
    s.duration_s = tidy(duration);
    place = g.position_m;
    speed = g.velocity_m_s;
    if g.origin ~= "home" || ~all(isnan(g.acceleration_m_s2)), return, end
    if ~isnan(g.thrust)
        if g.attitude_rad(3) ~= 0, return, end
        s.kind = "tilt";
        s.roll_deg = tidy(frames.radToDeg(g.attitude_rad(1)));
        s.pitch_deg = tidy(frames.radToDeg(g.attitude_rad(2)));
        s.thrust = tidy(g.thrust);
        return
    end
    pattern = [~isnan(place'), ~isnan(speed')];
    if isequal(pattern, [1 1 1 0 0 0])
        s.kind = "goto";
        s.smooth = g.shaped;
    elseif isequal(pattern, [0 0 1 1 1 0])
        s.kind = "speed";
        s.north_m_s = tidy(speed(1));
        s.east_m_s = tidy(speed(2));
    elseif isequal(pattern, [1 1 0 0 0 1]) && speed(3) > 0
        s.kind = "land";
        s.sink_m_s = tidy(speed(3));
    else
        return
    end
    if pattern(1), s.north_m = tidy(place(1)); s.east_m = tidy(place(2)); end
    if pattern(3), s.height_m = tidy(0 - place(3)); end
    s.nose_deg = tidy(frames.radToDeg(g.yaw_rad));
end

function w = windPlan(mission)
    w = struct("on", false, "beaufort", 4, "towards_deg", 90, "turbulence", "light", "gust", false, "gust_start_s", 0, ...
        "gust_length_m", 20, "gust_hold_m", 60, "kept", false);
    if ~isfield(mission, "environment"), return, end
    e = mission.environment;
    presets = wind_presets().wind_presets;
    speed = norm(e.wind_ned_m_s);
    w.on = speed > 0 || any(e.gust_ned_m_s) || e.level.wind ~= env.WindModel.steady;
    if ~w.on, return, end
    [~, i] = min(abs(presets.beaufort.mean_speed_m_s - speed));
    w.beaufort = presets.beaufort.force(i);
    w.towards_deg = tidy(mod(frames.radToDeg(atan2(e.wind_ned_m_s(2), e.wind_ned_m_s(1))), 360));
    w.turbulence = "none";
    if e.level.wind ~= env.WindModel.steady
        names = ["light", "moderate", "severe"];
        [~, i] = min(abs([presets.turbulence.light_m_s, presets.turbulence.moderate_m_s, presets.turbulence.severe_m_s] - e.wind_speed_20ft_m_s));
        w.turbulence = names(i);
    end
    w.gust = any(e.gust_ned_m_s);
    if w.gust
        w.gust_start_s = tidy(e.gust_start_s);
        w.gust_length_m = tidy(e.gust_length_m);
        w.gust_hold_m = tidy(e.gust_hold_m);
        if isinf(w.gust_hold_m), w.gust_hold_m = -1; end
    end
    again = mission_wind_environment(w, e);
    w.kept = isempty(again) || ~near(again.wind_ned_m_s, e.wind_ned_m_s) || ~near(again.gust_ned_m_s, e.gust_ned_m_s) || ...
        again.level.wind ~= e.level.wind || ~near(again.wind_speed_20ft_m_s, e.wind_speed_20ft_m_s);
end

function yes = near(a, b), yes = all(abs(a - b) < 1e-9); end

function x = tidy(x)
    % Without the rounding error of a conversion: 10 deg and not 10.000000000000002. Such a number also survives the way through JSON text.
    x = round(x, 9);
end
