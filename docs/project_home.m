%[text] # Flight of a multicopter: theory and simulation
%[text] This project simulates a quadcopter from the command of the pilot to the motion of the body. The chapters below explain the physics and the control laws behind it. Each one states its conventions and assumptions, derives the equations and tests them against the simulation.
%[text] ## Chapters
%[text] A click on a title opens the chapter. *Run* in the Live Editor tab then fills in its values and plots.
%[text:table]
%[text] | Chapter | Question it answers |
%[text] | --- | --- |
%[text] | [1. Frames and attitude](live/math_frames.m) | How are position and orientation described? |
%[text] | [2. Motion of the body](live/math_body.m) | How do forces and moments move the vehicle? |
%[text] | [3. Propeller](live/math_propeller.m) | How much thrust and torque does a turning propeller give? |
%[text] | [4. Electric motor](live/math_motor.m) | How fast does a rotor follow its command, and what limits it? |
%[text] | [5. Air, wind and battery](live/math_environment.m) | What do the surroundings and the energy supply change? |
%[text] | [6. Control allocation](live/math_allocation.m) | Which rotor speeds give the wanted thrust and moments? |
%[text] | [7. Flight control](live/math_control.m) | How does the vehicle hold its attitude and position? |
%[text] | [8. Course of a flight](live/math_mission.m) | How does it take off, follow setpoints and land? |
%[text] | [Reference](live/reference.m) | Which levels, rates and values does the model use? |
%[text:table]
%%
%[text] ## The simulation model
%[text] The button opens the Simulink model `uav_first_flight`. The shortcuts in the Project tab fly it, plot the last flight and replay it; the [Simulink guide](SIMULINK_GUIDE.md) explains its pages.
  %[control:button:open_model]{"position":[1,2]}
open_project_home("model");
%%
%[text] ## Conventions of all chapters
%[text] - **World:** the axes point north, east and down (NED), so height above the start is a negative third coordinate.
%[text] - **Body:** the axes point forward, right and down (FRD).
%[text] - **Orientation:** a unit quaternion $ q = (w, x, y, z) $ turns body coordinates into world coordinates.
%[text] - **Units:** SI, angles in radians.
%[text] - **Values:** the tables read every parameter from the configuration of the project when a chapter runs. \
%[text] A chapter adds only what is special to it.

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"inline"}
%---
%[control:button:open_model]
%   data: {"label":"Open the model","run":"Section"}
%---
