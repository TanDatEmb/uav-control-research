% Project shortcut "Fly a case...": pick a campaign case, fly it, keep the result in last_flight and plot it.
fly()

function fly()
    flight = fly_case();
    if isempty(flight), return, end   % cancelled: the last flight stays
    assignin("base", "last_flight", flight);
    viz.plotSet(flight.log, Visible=~batchStartupOptionUsed);
end
