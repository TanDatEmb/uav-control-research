# Simulink guide

How to open the model, fly it, read the result and change what it flies.
`models/uav_first_flight.slx` is edited directly and never rebuilt from a script ([ADR-0006](adr/0006-simulation-architecture.md) D80).
The model is a quadcopter with PX4-structured flight software and its own rigid-body, rotor and air models.
Where the numbers come from is in [PLANT_ARCHITECTURE.md](PLANT_ARCHITECTURE.md).

## Open it

1. Open the project `uav-control-research.prj` in MATLAB R2025b (Simulink required).
2. In the Project Shortcuts tab press "Open model", or run `open_system('models/uav_first_flight')`.
3. Optional: the very first flight builds every block, about 4 minutes. If the release you use has a file `build_files_...zip` for your
   MATLAB release and system, `install_build_files("<file>")` puts it in place and the first flight starts in about 20 s.
   Use only files from a release of this repository: MATLAB runs them as code.

The top page looks like this:

![Top page of the model: flight software, simulated world, observe](assets/simulink_top.png)

| Block | What it is |
|---|---|
| `flight_stack` (blue) | The flight software: ideal estimator, sequencer, controllers, allocator. Reads estimate topics only. |
| `scenario` (green) | The experiment: mission and wind. |
| `vehicle` (orange) | The physics: rotors, battery, air, rigid body, ground contact. |
| `settings` (grey) | Which flight and which model levels the next run uses. |
| `monitor` and `flight_analysis` (grey) | What you look at: live gauges and sliders, and the charts during and after the flight. |

Colour means the role of a block and nothing else.
The list "Start here" on the canvas links to the actions below.

## Fly

Both ways fly the flight that the `settings` block shows. The default is `config/scenario_first_flight.m`: arm, take off to 2.5 m, move 2 m north, rise 0.5 m, land (45 s).

- **Fly in real time with the 3D view.** Link "Fly in real time" on the top page, or "Fly live in 3D" on the monitor.
  The run is paced to the clock and a 3D window follows the vehicle. It waits 1 to 2 s at t = 0, while Simulink prepares its log.
- **Fly at full speed.** Link "fly at full speed" on the top page, or press Run in Simulink.
  A 45 s flight takes a few seconds once the model is compiled; the very first compile takes 3 to 4 minutes (170 to 248 s measured, [issue #380](https://github.com/TanDatEmb/uav-control-research/issues/380)), unless you installed build files (step 3 above).

With the stop time `inf` a flight goes on until you press Stop. Its log keeps the last 10 minutes, and the signals of the 4 kHz physics are logged at 500 Hz. A flight with any other stop time logs every sample.

Both leave the model unchanged: pacing and the 3D view last for one run and are never saved.

## Read the result

- **During the flight:** open the monitor page (button "Open the monitor").

  ![Flight monitor 15 s into the flight: attitude, height, motor speeds, position, power, sliders](assets/simulink_monitor.png)

  Press Ctrl+D once after opening, then the sliders work, also in flight.
  The red band on the motor gauges starts at the maximum motor speed.
- **Charts:** button "Open the charts" shows the charts page, which also fills during the flight.

  ![Flight log charts: position, velocity, attitude, rates, commands, motor speeds and battery](assets/simulink_charts.png)

  Each motor has its own chart with its speed and, dashed, the commanded speed.
- **After the flight:** link "analyse the log" opens all charts and numbers of the last flight in one window. Its last two tabs are the control quality of every loop, for any flight, and the step responses.
  It reads the variable `out` that the Run button or the links leave in the workspace, so a flight from a project shortcut does not count.
- **Replay:** link "replay it in 3D" plays the same flight again in its own 3D window, in real time. MATLAB stays free meanwhile; close the window to end it.
  For a video run `canvas_action("video", "uav_first_flight")`: it writes `results/replay_last_run` and keeps MATLAB busy for about as long as the flight.
- **Outside Simulink:** the "Analyze last flight", "Plot last flight" and "3D replay" shortcuts show the latest flight, whether it was flown with the Run button or with a shortcut (whichever ended later). The analysis uses the parameters and gains that flight was flown with.

## Change the flight

Sliders on the monitor change the run, not the file:

| Section | Sliders |
|---|---|
| Change the flight | target height, fly north, push forward (a force in N) |
| Tune the controller | roll, pitch and yaw rate gain; roll, pitch and yaw angle gain |

A moved slider changes `k` in the open model, and later runs keep that value until you move the slider back or load the model again.
The file stays unchanged: close the model without saving to drop the moved values.
"Target height" and "fly north" move a waypoint. A flight that starts in the air and a mission have none, so these two are pale and say "Double-click to connect": leave them, they come back with the next flight that has waypoints. Press Ctrl+D once before you move them again.

For a change that stays, edit the file in `config/`.
The links "the mission", "the vehicle" and "the gains" on the top page open them:

| Link | File |
|---|---|
| the mission | `config/scenario_first_flight.m` |
| the vehicle | `config/vehicle/rigid_body_params.m` |
| the gains | `config/ctrl/px4_default_gains.m` |

Parameter values live in `config/`; no number is typed on the canvas. The window "Flight setup" (below) changes the open model only, and no file in `config/`.
A changed file in `config/` reaches the model only when the model is loaded again: close it without saving and open it, or run `get_param('uav_first_flight','ModelWorkspace').reload`.
Run does not read `config/` again; it only refreshes the texts and scales on the canvas.

## Flight setup

In the Project Shortcuts tab press "Flight setup". One window sets the flight, the vehicle, the controller and the model levels, without editing files.
**What the window shows is what the next Run flies:** a change acts on the open model at once, there is no Apply button.

- **Changes:** the button at the top right says "All defaults" or, for example, "3 changes". It lists each changed value, old and new, and puts one or all back.
  The list compares with the defaults or with the last Run. Undo and Redo (Ctrl+Z, Ctrl+Y) step through your changes.
- **Mission:** choose a mission, or "New", and change it step by step. The map shows the places from above, the timeline the steps, the height and the wind.
  Drag a point, the edge of a block to make it last longer, a block to move it, the height line or the gust; or type the numbers of the selected step on the right.
  A mission starts with Takeoff, and Land is always the last step: the vehicle disarms after it and arms once per flight. The page says why it refuses another order.
  The wind is one setup for the whole flight: Beaufort force, direction, turbulence and one gust. It switches on rotor drag and body drag, without which wind has no effect.
  The files in `config/scenario/` do not change; "Save as…" keeps your mission under a name. A flight that is not made of steps, as `first_flight`, can be flown but not edited.
- **Vehicle:** mass, inertia, arm length, thrust constant, motor lag and delay, motor tilt, ESC current limit and battery capacity, with thrust to weight and hover thrust computed from them.
  A vehicle that cannot fly stays in the window with the reason, the model keeps the last one that can, and Run waits. A number outside its limits is refused.
- **Controller:** all gains and limits with the names, units and limits of PX4; they also act during a flight. The gains never follow the vehicle by themselves.
  When they do not fit, "Calculate from vehicle" shows the present and the calculated values side by side, and "Load into controller" takes the ones you tick.
- **Test step:** "Fly step" flies the chosen step with the vehicle and levels of the window and draws the response, with rise time, overshoot and settling time.
- **Model:** the level of each part, or all at once: simple, detailed, most detailed.
- **Run and Stop** act on the open model. **Analyze and Replay 3D** show the latest flight (also one flown from a shortcut) and need a flight first. Analyze has all charts of the flight, with the spectra, the spectrograms and the wind.

Mission, vehicle and gains can be saved under a name of your own (files in your MATLAB preferences folder). Flight, vehicle and levels wait for the end of a run.
All of it is lost when the model closes. The two windows of v1.3 still open with `tuning_panel` and `vehicle_panel`; the next two sections describe them.

## Tune the gains

`tuning_panel` lists every gain and limit of the PID cascade with the names, units and limits of PX4, so a value can be copied to QGroundControl.

- **Change a value:** move a slider or type a number. It acts at once, also during a flight. Rows marked "next flight" are read at the start of a flight.
  A value outside the limits, or one that the controller refuses, changes nothing; the line at the bottom says why.
- **Gain set:** the PX4 defaults, the tuned set, or sets saved under your own name. Saved sets are files in your MATLAB preferences folder, not in the repository.
- **Fly step:** flies the chosen step on this model and draws the response over the one before it, with rise time, overshoot and settling time.
  The first flight, or one after a change of the model, builds the model first, which takes minutes; the bottom line says what is running and counts the seconds.
- **Fly mission** flies a mission with these values; "Control quality page" then shows its numbers.
  The page has two tabs. "Control quality" works for any flight: every loop (body rate, attitude, velocity, position, three axes each) shows setpoint and estimate over the flight, the error, and numbers (RMS, largest, error while holding and while moving, delay behind the setpoint); a strip shows when a motor was at its limit. "Step responses" needs steps of the setpoint and says why a loop has none.

The test flights use a motor lag of 35 ms, for which the tuned set was made. Run in Simulink flies with the motor of the model. With an applied vehicle both fly that vehicle.
Changed values stay when you choose another flight in Settings, and are lost when the model closes.

## Set up the vehicle

`vehicle_panel` sets the vehicle before a flight, without editing files:
mass, the three inertias, arm length, thrust constant, motor lag speeding up and slowing down, command delay, motor tilt (one angle, or one for each motor, 0 to 5 deg),
ESC current limit and battery capacity. Each row shows its unit, its default and its limits.

- **Arm length and thrust constant** move the rotors and the thrust of the vehicle, and the mixer gets the same rotor positions (profile `x500_corrected`; `px4_v1_18_sitl` keeps the positions of PX4). The drag torque of the propellers follows the thrust constant.
  With upright motors the mixer matrix stays the same, because it is normalised as in PX4; what changes is the torque behind each command, so the loops get faster or slower.
  The inertia and the gains do not change by themselves: the window says how much each loop changes and when the hover thrust of the controller no longer fits.

- **Computed values:** thrust-to-weight ratio, hover thrust, hover rotor speed and the factor for `MC_YAWRATE_K` that a tilt asks for follow the numbers you type.
  A vehicle that cannot hover, an inertia that breaks the triangle inequality or a number outside its limits is refused with a message, and the model stays as it was.
- **Apply to the model:** the next flight, from the shortcuts or with Run, uses the vehicle; no block is built again. Not during a run.
  "Update the controller" lets the controller's hover thrust follow the new mass; without it only the vehicle changes. "Also apply the yaw gain" sets `MC_YAWRATE_K` to the default times the factor.
- **Configurations:** the defaults, the motor lag of 35 ms, or sets saved under your own name (files in your MATLAB preferences folder, not in the repository). The name of the applied configuration is in the flight log (`log.vehicle_name`).
- **Motor lag at level L1:** the motor of level L1 cannot be slower than its own time constant (about 25 ms for the x500; the note in the window shows it). A slower lag is refused there; level L0 takes any lag.
Changed values stay when you choose another flight in Settings, and are lost when the model closes.

## Settings block

Double-click `settings` on the top page, or use the link "flight and model levels".
The block shows the flight and the model set that the next run uses.

![Settings dialog: flight, model set and the level of each part](assets/simulink_settings.png)

- **Flight:** one of the flights in `config/scenario/first_flight_cases.m`.
- **Model set:** fills in the level of all parts at once. Change a single part and the set shows "custom".
- **Parts:** propeller, motor and ESC (they change together), rotor on the body, battery, air density, wind, drag of the body, airmode, ESC telemetry (on or off; nothing in the loop reads it).

Stop the run before you choose; during a run the dialog refuses.
A choice writes no file. It lasts until the model is closed or loaded again, then the default flight and levels are back.
Closing the model takes the choice out of `model_data.sldd` too. If MATLAB ever asks whether to save that file, answer no: the project makes it again from `icd/` and `config/`.

## Look inside

- "the physics" opens `vehicle/physics`, one level below `vehicle`; "the flight software" opens `flight_stack`.
- Every MATLAB Function block calls one function in `src/`; the model only wires them.
- Every line that crosses a block boundary has a name, with a unit in its signal object.
- One rule for lines and tags on every page: a line joins two neighbours, a tag `[name]` carries a signal farther or to several readers.
  A signal that goes back always passes a `1/z` block (Unit Delay); the top page has none, its loops pass theirs one level down.
- The colour of a page area or its heading gives the rate; the colour of a tag gives the kind of signal: blue setpoint, green estimate, yellow status, pink physics, grey parameter.

## Check and edit

- `check('Mode','affected')` runs the tests of the files you changed; plain `check` runs all of them (see [CONTRIBUTING.md](../CONTRIBUTING.md)).
- On this branch the `.slx` is edited in the Simulink window or by MATLAB commands on the file, never as text and never rebuilt.
  One PR at a time may change it ([AGENTS.md](../AGENTS.md) rule 6).
