% Project shortcut "Fly first flight": fly it on the model, keep the result in last_flight and plot it.
last_flight = fly_case("first_flight");
viz.plotSet(last_flight.log, Visible=~batchStartupOptionUsed);
