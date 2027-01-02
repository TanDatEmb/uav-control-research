function mission = mission_from_plan(base, plan)
%MISSION_FROM_PLAN The mission of a plan of the Mission page (issue #416).
%   mission = mission_from_plan(base, plan): plan as tools/mission_plan.m makes it from the mission base, then edited. What did not change
%   is taken from base bit for bit, so an unedited plan gives base. A changed wind also sets the model levels it needs: propeller and
%   body with drag, and turbulence. Without wind these levels are again the ones chosen for the model.
%   Error id: mission:plan, with a text for the user.
    mission_check_order(plan.steps);
    was = mission_plan(base);
    mission = base;
    if ~isequal(plan.steps, was.steps)
        if isempty(plan.steps) || numel(plan.steps) > 64, error("mission:plan", "A mission has 1 to 64 steps."); end
        ticks = zeros(1, numel(plan.steps));
        segments = base.segments(ones(1, numel(plan.steps)));
        for i = 1:numel(plan.steps)
            s = plan.steps(i);
            if ~any(s.from == 0:numel(was.steps)), error("mission:plan", "Step %d does not come from this mission.", i); end
            ticks(i) = s.duration_s / 0.02;
            if ~(isfinite(ticks(i)) && ticks(i) > 0.5 && abs(ticks(i) - round(ticks(i))) < 1e-6)
                error("mission:plan", "Step %d must last a multiple of 0.02 s.", i);
            end
            if s.from > 0 && isequal(rmfield(s, "duration_s"), rmfield(was.steps(s.from), "duration_s"))
                segments(i) = base.segments(s.from);
            else
                segments(i) = segment(s, i, base.segments(max(1, s.from)));
            end
        end
        starts = [0, cumsum(round(ticks))] / 50;   % s, from whole ticks: no rounding error adds up
        for i = 1:numel(segments), segments(i).start_s = starts(i); end
        mission.segments = segments;
        mission.duration_s = starts(end);
        ctrl.missionTable(mission.arm_time_s, segments);
    end
    if ~isequal(plan.wind, was.wind), mission = blow(mission, plan.wind); end
end

function g = segment(s, i, g)
    numbers = [s.north_m, s.east_m, s.height_m, s.nose_deg, s.north_m_s, s.east_m_s, s.sink_m_s, s.roll_deg, s.pitch_deg, s.thrust];
    if ~all(isfinite(numbers)), error("mission:plan", "Step %d has a value that is no number.", i); end
    none = NaN(3, 1);
    [g.position_m, g.velocity_m_s, g.acceleration_m_s2, g.attitude_rad] = deal(none);
    g.yaw_rad = frames.degToRad(s.nose_deg);
    g.origin = "home";
    g.shaped = false;
    g.thrust = NaN;
    if isfield(g, "measure"), g.measure = 0; end   % what the file measures in this step may not fit the new one
    if any(s.kind == ["takeoff", "goto", "speed"]) && s.height_m <= 0, error("mission:plan", "Step %d must be above the ground.", i); end
    switch s.kind
        case {"takeoff", "goto"}
            g.position_m = [s.north_m; s.east_m; -s.height_m];
            g.shaped = logical(s.smooth);
        case "speed"
            g.position_m = [NaN; NaN; -s.height_m];
            g.velocity_m_s = [s.north_m_s; s.east_m_s; NaN];
        case "land"
            if s.sink_m_s <= 0, error("mission:plan", "Step %d must sink faster than 0 m/s.", i); end
            g.position_m = [s.north_m; s.east_m; NaN];
            g.velocity_m_s = [NaN; NaN; s.sink_m_s];
        case "tilt"
            if s.thrust <= 0 || s.thrust > 1, error("mission:plan", "The thrust of step %d must be above 0 and at most 1.", i); end
            g.attitude_rad = [frames.degToRad(s.roll_deg); frames.degToRad(s.pitch_deg); 0];
            g.thrust = s.thrust;
            g.yaw_rad = 0;
        otherwise, error("mission:plan", "Step %d cannot be edited.", i);
    end
end

function mission = blow(mission, w)
    needs = ["wind", "propeller", "body_aero"];
    levels = struct();
    if isfield(mission, "levels"), levels = mission.levels; end
    if ~w.on
        if isfield(mission, "environment"), mission = rmfield(mission, "environment"); end
        levels = rmfield(levels, intersect(needs, string(fieldnames(levels))'));
    else
        if w.gust && w.turbulence == "none", error("mission:plan", "A gust needs turbulence: its size follows from it."); end
        if ~all(isfinite([w.beaufort, w.towards_deg, w.gust_start_s, w.gust_length_m, w.gust_hold_m])), error("mission:plan", "A value of the wind is no number."); end
        if w.gust && (w.gust_length_m <= 0 || w.gust_start_s < 0), error("mission:plan", "The gust must rise over more than 0 m and not start before the flight."); end
        nominal = environment_params().environment_params;
        if isfield(mission, "environment"), nominal = mission.environment; end
        mission.environment = mission_wind_environment(w, nominal);
        levels.wind = mission.environment.level.wind;
        if ~isfield(levels, "propeller") || levels.propeller == propulsion.PropellerModel.gzHover, levels.propeller = propulsion.PropellerModel.gzFull; end
        if ~isfield(levels, "body_aero") || levels.body_aero == aero.BodyAeroModel.none, levels.body_aero = aero.BodyAeroModel.quadraticDrag; end
    end
    if isfield(mission, "levels"), mission = rmfield(mission, "levels"); end
    if ~isempty(fieldnames(levels)), mission.levels = levels; end
end
