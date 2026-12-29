%[text] # Flight of a multicopter: theory and simulation
%[text] This project simulates a quadcopter from the flight setpoint to the motion of the body. The chapters below explain the physics and the control laws behind it. Each one states its conventions and assumptions, derives the equations and compares them with the simulation.
%[text] New here? [Getting started](matlab:open_project_file('examples/getting_started.m')) flies the model, reads the result and compares two settings.
%[text] ## Chapters
%[text] Open the project first: the links call a function of the project folder `tools`, which is on the path only while the project is open.
%[text] A click on a title opens the chapter. *Run* in the Live Editor tab then fills in its values and plots. The theory holds for any vehicle: the section *Parameters: the form* of a chapter takes your own numbers, and all results follow them.
%[text:table]
%[text] | Chapter | Question it answers |
%[text] | --- | --- |
%[text] | [1. Frames and rotations](matlab:open_project_file('docs/live/math_frames.m')) | How are position and orientation described? |
%[text] | [2. Motion of the body and ground contact](matlab:open_project_file('docs/live/math_body.m')) | How do forces and moments move the vehicle? |
%[text] | [3. Propeller](matlab:open_project_file('docs/live/math_propeller.m')) | How much thrust and torque does a turning propeller give? |
%[text] | [4. Electric motor](matlab:open_project_file('docs/live/math_motor.m')) | How fast does a rotor follow its command, and what limits it? |
%[text] | [5. Battery](matlab:open_project_file('docs/live/math_battery.m')) | How does the voltage fall with charge and load, and how much power is there? |
%[text] | [6. Air, wind and drag](matlab:open_project_file('docs/live/math_environment.m')) | What does the air change, at rest and in gusts? |
%[text] | [7. Sharing the control among the motors](matlab:open_project_file('docs/live/math_allocation.m')) | Which rotor speeds give the wanted thrust and moments, and what gives way? |
%[text] | [8. Control](matlab:open_project_file('docs/live/math_control.m')) | How does the vehicle hold its attitude and position? |
%[text] | [9. Signals, takeoff and landing](matlab:open_project_file('docs/live/math_mission.m')) | How are signals filtered, and how does the vehicle take off and notice the ground? |
%[text] | [Reference](matlab:open_project_file('docs/live/reference.m')) | Which levels, rates and values does the model use? |
%[text:table]
%%
%[text] ## The simulation model
%[text] The button opens the Simulink model `uav_first_flight`. The shortcuts in the Project tab fly it, plot the last flight and replay it; the [Simulink guide](matlab:open_project_file('docs/SIMULINK_GUIDE.md')) explains its pages.
  %[control:button:open_model]{"position":[1,2]}
open_project_home("model");
%%
%[text] ## Conventions of all chapters
%[text] - **World:** the axes point north, east and down (NED), so height above the start is a negative third coordinate.
%[text] - **Body:** the axes point forward, right and down (FRD).
%[text] - **Orientation:** a unit quaternion $ q = (w, x, y, z) $ turns body coordinates into world coordinates.
%[text] - **Units:** SI, angles in radians.
%[text] - **Values:** a parameter that you leave empty in a form is read from the configuration of the project when the chapter runs. \
%[text] A chapter adds only what is special to it.

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"inline"}
%---
%[control:button:open_model]
%   data: {"label":"Open the model","run":"Section"}
%---
