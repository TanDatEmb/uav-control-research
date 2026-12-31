function f = analyze_last_flight()
%ANALYZE_LAST_FLIGHT All charts and numbers of the latest flight in one window (project shortcut, issue #358).
%   The latest flight is the one of the Run button or of a shortcut, whichever ended later (tools/latest_flight.m), shown with
%   the parameters it was flown with. Error id: shortcuts:noFlight (also for a last_flight without its parameters).
    flight = latest_flight();
    if isempty(flight)
        error("shortcuts:noFlight", "No flight yet in this session: use the shortcut ""Fly first flight"" or the Run button first.");
    end
    if isempty(flight.p)
        error("shortcuts:noFlight", "The last flight has no parameters: fly it again.");
    end
    f = viz.flightAnalysis(flight.log, flight.p, Visible = ~batchStartupOptionUsed, HoverThrust = flight.hover_thrust);
end
