% Project shortcut "3D replay": play the latest flight (Run button or shortcut) in 3D, in real time. For a video call viz.replay3d with a file.
replay()

function replay()
    flight = latest_flight();
    if isempty(flight)
        error("shortcuts:noFlight", "No flight yet in this session: use the shortcut ""Fly first flight"" or the Run button first.");
    end
    viz.replay3d(flight.log, flight.p_rotor, Visible=~batchStartupOptionUsed);
end
