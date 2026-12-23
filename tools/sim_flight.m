function out = sim_flight(in)
%SIM_FLIGHT Run one input of tools/flight_input.m with sim, without the warning about the Dashboard sliders (issue #98).
%   While the input replaces k, Simulink warns that the sliders lost it; they have it back after the run
%   (tests/dashboardPanelTest.m). Only this warning is off, only during the run, also when the run fails.
    previous = warning("off", "SimulinkHMI:errors:NonExistantBoundVariable");
    back = onCleanup(@() warning(previous));
    out = sim(in);
end
