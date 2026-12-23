% Project shortcut "Plot last flight": the standard plots of last_flight.
if ~exist("last_flight", "var") || isempty(last_flight)
    error("shortcuts:noFlight", "No flight yet in this session: use the shortcut ""Fly first flight"" first.");
end
viz.plotSet(last_flight.log, Visible=~batchStartupOptionUsed);
