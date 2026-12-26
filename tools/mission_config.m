function cfg = mission_config(mission)
%MISSION_CONFIG The run_loop cfg of a flight in segments (issue #319).
%   cfg = mission_config(mission) takes the struct of config/scenario/mission_step_responses.m (arm_time_s, duration_s,
%   seed, segments): profile x500_corrected at rest on the ground, position and attitude control closed. Add other cfg
%   fields afterwards, for example cfg.gains or cfg.levels. Needs src, config/vehicle and config/scenario on the path.
    start = plant.groundRestState(rigid_body_params().rigid_body_params, ground_contact_params().ground_contact_params);
    cfg = struct("duration_s", mission.duration_s, "profile", "x500_corrected", "initial_state", start, ...
        "thrust_sp", zeros(3, 1), "attitude_control", true, "position_control", true, "seed", mission.seed, "mission", mission);
end
