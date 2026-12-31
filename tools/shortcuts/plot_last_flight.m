% Project shortcut "Plot last flight": the standard plots of the latest flight (Run button or shortcut).
plot_flight()

function plot_flight()
    flight = latest_flight();
    if isempty(flight)
        error("shortcuts:noFlight", "No flight yet in this session: use the shortcut ""Fly first flight"" or the Run button first.");
    end
    viz.plotSet(flight.log, Visible=~batchStartupOptionUsed);
end
