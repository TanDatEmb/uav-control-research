% Project shortcut "3D replay": show last_flight in 3D and write the video to results/.
if ~exist("last_flight", "var") || isempty(last_flight)
    error("shortcuts:noFlight", "No flight yet in this session: use the shortcut ""Fly first flight"" first.");
end
replay(last_flight)

function replay(flight)
    file = fullfile(currentProject().RootFolder, "results", "replay_" + flight.name + ".mp4");
    [~, written] = viz.replay3d(flight.log, flight.p_rotor, file, Visible=~batchStartupOptionUsed);
    fprintf("Video: %s\n", written);
end
