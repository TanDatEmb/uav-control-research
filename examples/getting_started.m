%[text] # Getting started
%[text] You will fly the quadcopter, read the result, change one setting and compare the two flights.
%[text] Open the project `uav-control-research.prj` in MATLAB R2025b with Simulink, then run this script section by section. It also runs as a whole.
%[text] MATLAB compiles the model before a flight. On a laptop the whole script took about five minutes the first time and under one minute after that (measured on 2026-12-27).
%%
%[text] ## 1. Set up the session
%[text] This puts the folders of the project on the path and reads the parameters of the default flight from `config/`.
p = home_setup();
%%
%[text] ## 2. Choose a flight and fly it
%[text] In the model, the block `settings` shows the flight and the model set that the next run uses. Double-click it to choose, then press Run. The button below opens the model.
  %[control:button:open_model]{"position":[1,2]}
open_project_home("model");
%%
%[text] This section does the same without the window. It takes the flight `first_flight`: arm, take off, move north, rise, land.
cases = first_flight_cases();
c = cases([cases.name] == "first_flight");
cfg = case_config(c);
default_flight = run_flight(cfg);
%%
%[text] ## 3. Watch the flight and read it
%[text] While a run goes on, the button "Open the monitor" on the top page shows attitude, height, motor speeds, position and power. To follow the vehicle in 3D, use the link "Fly in real time".
%[text] After a run in the model, the link "analyse the log" shows every chart of the flight in one window. The same window for the flight above:
analysis = viz.flightAnalysis(default_flight, p, Visible = ~batchStartupOptionUsed);
%[text] Solid lines are estimates or measurements and dashed lines are setpoints. The grey band is the time in flight.
%%
%[text] ## 4. Change one setting and fly again
%[text] In the block `settings`, the model set `x500_L1` switches every part to a more detailed model: motor, battery, turbulent wind, drag and more. The flight and the controller stay the same.
sets = variant_sets();
detailed = cfg;
detailed.levels = sets.x500_L1;
detailed_flight = run_flight(detailed);
%%
%[text] ## 5. Compare the two flights
flights = {default_flight, detailed_flight};
names = ["x500_L0", "x500_L1"];
comparison = figure("Name", "Two model sets", "Position", [100 100 1100 800], "Visible", ~batchStartupOptionUsed);
theme(comparison, "light");
layout = tiledlayout(comparison, 3, 1);
titles = ["Height (m)", "Distance north (m)", "Battery voltage (V)"];
panels = [nexttile(layout), nexttile(layout), nexttile(layout)];
curves = gobjects(1, 2);
for j = 1:2
    flight = flights{j};
    bus = flight.signals.power_bus;
    times = {flight.time_s, flight.time_s, seconds(bus.Time)};
    values = {-flight.state(:, 3), flight.state(:, 1), bus.bus_voltage_v};
    for i = 1:3
        hold(panels(i), "on");
        curve = plot(panels(i), times{i}, values{i});
        title(panels(i), titles(i));
        grid(panels(i), "on");
    end
    curves(j) = curve;
end
xlabel(panels(3), "time (s)");
legend(panels(3), curves, names, "Interpreter", "none", "Location", "southwest");
%[text] The height is almost the same. The step north overshoots less with the detailed set. The ideal source holds a constant voltage. The battery of the detailed set starts higher, fully charged, and sags under load.
%[text] The numbers of the two flights, as the acceptance cases of the project judge them:
contact = ground_contact_params().ground_contact_params;
motor = motor_params().motor_params;
metrics = [eval.caseMetrics(c, cfg, default_flight, contact, motor), eval.caseMetrics(c, detailed, detailed_flight, contact, motor)];
disp(rows2vars(struct2table(metrics, "RowNames", names)))
%[text] The limits of this flight are in [`docs/requirements.csv`](matlab:open_project_file('docs/requirements.csv')). The detailed set misses some limits in the step cases of the acceptance campaign, because the controller keeps the gains of the simple model; see [issue #227](https://github.com/TanDatEmb/uav-control-research/issues/227).
%%
%[text] ## Where to go next
%[text] - [Simulink guide](matlab:open_project_file('docs/SIMULINK_GUIDE.md')): the pages of the model, the sliders and how to change the flight.
%[text] - [Theory chapters](matlab:open_project_file('docs/project_home.m')): the physics and the control laws, each with experiments.
%[text] - [Contributing](matlab:open_project_file('CONTRIBUTING.md')): how to change the project and add a module.

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"inline"}
%---
%[control:button:open_model]
%   data: {"label":"Open the model","run":"Section"}
%---
