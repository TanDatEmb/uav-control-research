% Project shortcut "Fly a case...": pick a campaign case, fly it, keep the result in last_flight and plot it.
chosen_flight = fly_case();
if ~isempty(chosen_flight)   % cancelled: the last flight stays
    last_flight = chosen_flight;
    viz.plotSet(last_flight.log, Visible=~batchStartupOptionUsed);
end
clear chosen_flight
