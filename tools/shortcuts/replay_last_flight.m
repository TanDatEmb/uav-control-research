% Project shortcut "3D replay": play last_flight in 3D, in real time. For a video call viz.replay3d with a file.
if ~exist("last_flight", "var") || isempty(last_flight)
    error("shortcuts:noFlight", "No flight yet in this session: use the shortcut ""Fly first flight"" first.");
end
replay(last_flight)

function replay(flight)
    viz.replay3d(flight.log, flight.p_rotor, Visible=~batchStartupOptionUsed);
end
