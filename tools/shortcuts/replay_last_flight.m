% Project shortcut "3D replay": show last_flight in 3D and write the video to results/.
if ~exist("last_flight", "var")
    error("shortcuts:noFlight", "No flight yet in this session: use the shortcut ""Fly first flight"" first.");
end
[~, replay_file] = viz.replay3d(last_flight.log, last_flight.p_rotor, ...
    fullfile(currentProject().RootFolder, "results", "replay_" + last_flight.name + ".mp4"), Visible=~batchStartupOptionUsed);
fprintf("Video: %s\n", replay_file);
