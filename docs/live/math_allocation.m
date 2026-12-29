%[text] # Sharing the control among the motors
%[text] The controllers ask for a moment about three axes and a thrust. Four motors have to produce all of it together, and none can give more than its maximum or less than nothing. This chapter derives how the request is shared, how large it can be, and what gives way when it is too large. Section 3 is a form: put in the numbers of a vehicle, run the page, and every result and plot below is computed for it.
%[text:tableOfContents]{"heading":"Contents"}
%%
%[text] ## 1. Conventions
%[text] The body frame points forward, right and down, so the thrust of a rotor is a force along $ -\\hat{z}\_b $, against the down axis of the body. A motor command $ u\_i $ lies between zero and one and stands for the share of the usable thrust of that motor. The controllers give their requests $ \\bar{\\tau}\_x $, $ \\bar{\\tau}\_y $ and $ \\bar{\\tau}\_z $ for the moments of roll, pitch and yaw and $ \\bar{T} $ for the thrust. A bar marks a request without unit.
%[text:table]
%[text] | Symbol | Meaning | Unit |
%[text] | --- | --- | --- |
%[text] | $ l\_x $, $ l\_y $ | distance of the rotors from the centre of mass, forward and sideways | m |
%[text] | $ c\_{\\tau f} $ | reaction torque of a rotor divided by its thrust, $ k\_Q/k\_F $ | m |
%[text] | $ s\_i $ | sense of rotation, 1 for counter-clockwise and -1 for clockwise, seen from above | 1 |
%[text] | $ T\_{min} $, $ T\_{max} $ | thrust of one rotor at the lowest and highest speed | N |
%[text] | $ B $, $ M $ | effectiveness matrix, mixer | |
%[text] | $ \\vec{\\sigma} $ | scales between the pseudo-inverse of $ B $ and the mixer, section 4.2 | 1/m for moments, 1 for thrust |
%[text] | $ f $ | factor of the thrust curve | 1 |
%[text:table]
%%
%[text] ## 2. Assumptions
%[text] 1. The vehicle has four rotors at the corners of a rectangle, with all thrust axes parallel; tilted motors are treated at the end of section 4.1 only. Rotors at opposite corners turn in the same sense.
%[text] 2. The centre of mass lies in the middle of the rectangle.
%[text] 3. The thrust grows with the square of the rotor speed, and the motors follow their commands at once. \
%%
%[text] ## 3. Parameters: the form
%[text] Replace `[]` by a number. An empty field keeps the value of this project.
project = home_setup();
p = allocation_data(project, ...
    lx = [], ...        % m, rotors in front of the centre of mass
    ly = [], ...        % m, rotors beside the centre of mass
    ctauf = [], ...     % m, reaction torque divided by thrust
    kF = [], ...        % N s^2/rad^2, thrust divided by the square of the speed
    omegamin = [], ...  % rad/s, lowest speed command
    omegamax = [], ...  % rad/s, highest speed command
    f = [], ...         % 1, factor of the thrust curve
    m = []);            % kg, mass of the vehicle
allocation_parameters(p)
%%
%[text] ## 4. Theory
%[text] %[text:anchor:effectiveness] ### 4.1 What one rotor does to the body
%[text] Rotor $ i $ at the position $ \\vec{r}\_i $ pushes with the thrust $ T\_i $ along $ \\hat{a} = -\\hat{z}\_b $. It produces a moment by its lever arm and, against its rotation, by the reaction torque:
%[text]{"align":"center"} $ \\vec{F}\_i = T\_i\\,\\hat{a}, \\qquad \\vec{\\tau}\_i = T\_i \\left( \\vec{r}\_i \\times \\hat{a} - s\_i c\_{\\tau f}\\,\\hat{a} \\right) \\qquad (1) $
%[text] Each rotor gives one column of the matrix $ B $, which turns four thrusts into moments and forces:
%[text]{"align":"center"} $ (\\vec{\\tau},\\,\\vec{F}) = B\\,\\vec{T} \\qquad (2) $
%[text] For the rectangle, with the rotors in the order front right, rear left, front left, rear right, the rows of (2) for roll, pitch, yaw and, with the sign reversed, for the force along the down axis read
%[text]{"align":"center"} $ \\left[ \\begin{array}{c} \\tau\_x \\\\ \\tau\_y \\\\ \\tau\_z \\\\ -F\_z \\end{array} \\right] = \\left[ \\begin{array}{cccc} -l\_y & l\_y & l\_y & -l\_y \\\\ l\_x & -l\_x & l\_x & -l\_x \\\\ c\_{\\tau f} & c\_{\\tau f} & -c\_{\\tau f} & -c\_{\\tau f} \\\\ 1 & 1 & 1 & 1 \\end{array} \\right] \\vec{T} \\qquad (3) $
%[text] The rows are perpendicular to one another. This is why a rectangle is convenient: each request can be met without disturbing the others.
%[text] %[text:anchor:motor_tilt] **Tilted motors.** Yaw is the weakest axis, because $ c\_{\\tau f} $ is short. A motor that leans by a small angle $ \\delta\_i $ square to its arm uses the arm itself. With the hub at $ (x\_i,\\,y\_i) $ and $ r\_i = \\sqrt{x\_i^2 + y\_i^2} $ its thrust axis is
%[text]{"align":"center"} $ \\hat{a}\_i = \\left( -s\_i \\sin\\delta\_i \\frac{y\_i}{r\_i},\\; s\_i \\sin\\delta\_i \\frac{x\_i}{r\_i},\\; -\\cos\\delta\_i \\right), \\qquad \\tau\_{z,i} = s\_i\\,T\_i \\left( r\_i \\sin\\delta\_i + c\_{\\tau f} \\cos\\delta\_i \\right) \\qquad (3a) $
%[text] The lean goes to the side on which both parts add. The columns of $ B $ follow from (1) with $ \\hat{a}\_i $ in place of $ \\hat{a} $; the angles may differ from motor to motor. The leaning thrusts also push sideways. Four motors can meet four requests, so roll, pitch, yaw and lift are met exactly and the side force is left as it comes: its two rows of $ B $ are set to zero. With equal angles it vanishes in hover and for pure yaw, and a roll or pitch moment brings a small one. With unequal angles a part can remain in hover, which the vehicle balances by leaning. If the two senses of rotation have different angles, the pair with the shorter lever has to carry more to hold the heading, and the largest lift drops.
%[text] ### 4.2 The mixer
%[text] The inverse question, which thrusts give a wanted moment and lift, has the pseudo-inverse of $ B $ as its answer. Each of its columns is divided by a scale, so that the same request means the same share of the motor range on every vehicle of the same shape; the result is the mixer $ M $, and the scales form the vector $ \\vec{\\sigma} $. The scale of yaw is the largest entry in its column, the scale of the thrust the mean size of the entries. For roll and pitch it is the length of the column divided by $ \\sqrt{N/2} $ for $ N $ rotors, and both use the larger of the two. For the rectangle the motor commands become
%[text]{"align":"center"} $ u\_i = \\bar{T} \\pm a\_x\\,\\bar{\\tau}\_x \\pm a\_y\\,\\bar{\\tau}\_y \\pm \\bar{\\tau}\_z, \\qquad a\_x = \\frac{\\min(l\_x,\\,l\_y)}{\\sqrt{2}\\,l\_y}, \\qquad a\_y = \\frac{\\min(l\_x,\\,l\_y)}{\\sqrt{2}\\,l\_x} \\qquad (4) $
%[text] with the signs of (3). Mass, thrust and size of the vehicle have dropped out; only the shape of the rectangle remains.
%[text] ### 4.3 When the request is too large
%[text] A command outside zero to one cannot be carried out. The request is then moved along one column $ \\vec{m} $ of the mixer. The step that brings motor $ i $ back to its limit $ u\_{lim,i} $, and the step for all motors, are
%[text]{"align":"center"} $ k\_i = \\frac{u\_{lim,i} - u\_i}{m\_i}, \\qquad K(\\vec{u}) = \\min(0,\\,\\min\_i k\_i) + \\max(0,\\,\\max\_i k\_i) \\qquad (5) $
%[text] taken over the motors outside their range. The step is made once in full and once more by half of what is then still needed:
%[text]{"align":"center"} $ \\vec{u} \\leftarrow \\vec{u} + K(\\vec{u})\\,\\vec{m}, \\qquad \\vec{u} \\leftarrow \\vec{u} + \\frac{1}{2}\\,K(\\vec{u})\\,\\vec{m} \\qquad (6) $
%[text] If two motors ask for steps in opposite directions, for example along the thrust when one is too high and another too low, this leaves the error in the middle between them. The order decides who gives way:
%[text] 1. The thrust is reduced to make room for roll and pitch. It is never raised.
%[text] 2. Roll is reduced, then pitch.
%[text] 3. Yaw is added last and is reduced first. It may use a small margin $ \\varepsilon $ above the full command, and the thrust is then reduced once more.
%[text] 4. What still lies outside zero to one is cut off at the limit. \
%[text] Roll and pitch come first because they hold the direction of the thrust and with it the vehicle in the air. A wrong heading does no harm. Two other orders exist: the thrust may also be raised to make room for roll and pitch, or for all three axes. They keep the control at low thrust and pay with lift that nobody asked for. The results below hold for the order above.
%[text] ### 4.4 The largest moment
%[text] For a request about one axis, the steps above lead to a closed result. For $ 0 \\le \\bar{T} \\le 1 $ and requests that are not negative (negative ones give the mirror image), the delivered roll, yaw and thrust, with the index $ d $, are
%[text]{"align":"center"} $ \\bar{\\tau}\_{x,d} = \\min\\left( \\bar{\\tau}\_x,\\; \\frac{1}{a\_x}\\,\\min\\left( \\bar{T},\\,\\frac{1}{2} \\right) \\right), \\qquad \\bar{T}\_d = \\min(\\bar{T},\\; 1 - a\_x\\,\\bar{\\tau}\_{x,d}) \\qquad (7) $
%[text]{"align":"center"} $ \\bar{\\tau}\_{z,d} = \\min\\left( \\bar{\\tau}\_z,\\; \\bar{T},\\; \\frac{1}{2},\\; 1 + \\varepsilon - \\bar{T} \\right), \\qquad \\bar{T}\_d = \\min(\\bar{T},\\; 1 - \\bar{\\tau}\_{z,d}) \\qquad (8) $
%[text] Pitch follows (7) with $ a\_y $. The largest requests that can be met are $ 1/(2 a\_x) $ for roll, $ 1/(2 a\_y) $ for pitch and one half for yaw; for a long rectangle one of the first two exceeds one. Two more things can be read from this. At low thrust the moment is limited by the thrust itself, because no motor can push downwards; with the motors at idle there is no control at all. At high thrust, roll keeps its full strength at the cost of lift, while yaw fades away.
%[text] In physical units, the largest moments, reached with half of the motors at full and half at the lowest thrust, are
%[text]{"align":"center"} $ \\tau\_{x,max} = 2\\,l\_y\\,(T\_{max} - T\_{min}), \\qquad \\tau\_{y,max} = 2\\,l\_x\\,(T\_{max} - T\_{min}), \\qquad \\tau\_{z,max} = 2\\,c\_{\\tau f}\\,(T\_{max} - T\_{min}) \\qquad (9) $
%[text] Since $ c\_{\\tau f} $ is much smaller than the arms, yaw is the weakest axis of a multicopter.
%[text] ### 4.5 What was not delivered
%[text] The controllers have to know which part of their request is missing, or their integrators would keep growing. The commands produce $ B\\,\\vec{u} $, and the scales $ \\vec{\\sigma} $ of section 4.2 turn it back into the units of the request. The missing part is
%[text]{"align":"center"} $ (\\bar{\\tau}\_x,\\,\\bar{\\tau}\_y,\\,\\bar{\\tau}\_z,\\,\\bar{T})\_{miss} = (\\bar{\\tau}\_x,\\,\\bar{\\tau}\_y,\\,\\bar{\\tau}\_z,\\,\\bar{T}) - \\vec{\\sigma} \\circ (B\\,\\vec{u}) \\qquad (10) $
%[text] The sign $ \\circ $ multiplies two vectors entry by entry. Here $ B $ has the four rows of (3).
%[text] %[text:anchor:motor_output] ### 4.6 From thrust to rotor speed
%[text] The mixer works with thrust, but the motor controller takes a speed. The speed command runs linearly from the lowest to the highest speed with a number $ x $ between zero and one, and the thrust follows the square law:
%[text]{"align":"center"} $ \\omega = \\omega\_{min} + x\\,(\\omega\_{max} - \\omega\_{min}), \\qquad T = k\_F\\,\\omega^2 \\qquad (11) $
%[text] The share $ u $ of the usable thrust is taken as a mix of a square and a linear part, and $ x $ follows from the inverse, with $ x = u $ for $ f = 0 $:
%[text]{"align":"center"} $ u = f\\,x^2 + (1 - f)\\,x, \\qquad x = -\\frac{1 - f}{2 f} + \\sqrt{ \\frac{(1 - f)^2}{4 f^2} + \\frac{u}{f} } \\qquad (12) $
%[text] This mix is not only an approximation. Putting (11) into $ u = (T - T\_{min})/(T\_{max} - T\_{min}) $ gives exactly the form (12), with the factor
%[text]{"align":"center"} $ f^{\*} = \\frac{\\omega\_{max} - \\omega\_{min}}{\\omega\_{max} + \\omega\_{min}} \\qquad (13) $
%[text] With $ f = f^{\*} $ the thrust is exactly linear in the command, and the controller sees the same gain at every thrust. With $ f = 0 $ the gain is too small near idle and too large near full thrust.
%[text] ### 4.7 The command in hover
%[text] In hover the four rotors carry the weight together. With a linear thrust curve this needs the command
%[text]{"align":"center"} $ \\bar{T}\_h = \\frac{m g/4 - T\_{min}}{T\_{max} - T\_{min}} \\qquad (14) $
%[text] A value near one half leaves as much room upwards as downwards and, by (7), allows the full roll moment without losing lift.
%%
%[text] ## 5. Results for the vehicle of the form
allocation_character(p)
%[text] The factor of the form should be close to $ f^{\*} $; a difference makes the control gain depend on the thrust. The command in hover should lie well inside the range from zero to one. A vehicle with a hover command near one cannot climb.
%%
%[text] ## 6. Experiments
%[text] The theory curves come from (7), (8), (11) and (13). The circles are results of the program, which carries out the steps (5) and (6) one by one. An agreement shows that the closed results and the program describe the same thing.
%[text] ### 6.1 A growing roll request
%[text] The thrust request stays at the hover command (14) while the roll request grows.
growing = allocation_roll(p);
%[text] The two sides move apart by the same amount until a motor reaches a limit. If the hover command is above one half, the upper limit comes first and the lift is reduced; if it is below, the lower limit comes first and the roll stops growing.
%%
%[text] ### 6.2 The largest moment at every thrust
%[text] A very large request is made for roll and for yaw, one at a time, at each thrust.
limits = allocation_limits(p);
%[text] The curve for roll holds for every vehicle after division by $ 1/a\_x $. The curve for yaw depends only on the margin $ \\varepsilon $.
%%
%[text] ### 6.3 Is the thrust linear in the command?
%[text] The share of the usable thrust over the command, for the factor of the form, for $ f = 0 $ and for the exact factor (13).
curve = allocation_thrust_curve(p);
%[text] The slope of a curve is the gain that the controller sees. Only the exact factor gives a slope of one everywhere.
%%
%[text] ## 7. Range of validity
%[text] The closed results (4), (7) and (8) hold for four rotors on a rectangle and for one axis at a time. For (7) the longer arm may be at most about three and a half times the shorter one. Beyond that, a mixer entry (4) for roll or pitch is below one fifth, and the program no longer reduces the request with these motors: at low thrust it then delivers more moment than (7), and more thrust than asked for. The form refuses such a vehicle. For requests about several axes at once, and for other positions of the rotors, the program uses the matrix $ B $ and the steps (5) and (6) in full. The voltage of the battery, the climb speed and the delay of the motors change the real thrust; the allocation does not know about them, and the controllers have to correct for it.
%%
%[text] ## Appendix: where the equations are in the program
%[text:table]
%[text] | Equations | Block of the model | Function |
%[text] | --- | --- | --- |
%[text] | (1), (2) | computed once | [effectivenessMatrix](matlab:open_project_file('src/+alloc/effectivenessMatrix.m')) |
%[text] | (3a) | computed once | [motorAxes](matlab:open_project_file('src/+propulsion/motorAxes.m')) |
%[text] | (4), scales | computed once | [mixMatrix](matlab:open_project_file('src/+alloc/mixMatrix.m')) |
%[text] | (5), (6), (10) | `flight_stack/allocation_and_output/control_allocator` | [allocate](matlab:open_project_file('src/+alloc/allocate.m')); [allocateAirmode](matlab:open_project_file('src/+alloc/allocateAirmode.m')) for the two other orders |
%[text] | (11), (12) | `flight_stack/allocation_and_output/output_stage` | [motorOutput](matlab:open_project_file('src/+alloc/motorOutput.m')) |
%[text:table]
%[text] The parameter KM of PX4 is $ s\_i\\,c\_{\\tau f} $. The order of section 4.3 corresponds to the airmode disabled. Motors whose entry in the column of the mixer is very small are skipped in (5). A motor that is disarmed gets its own fixed command instead of (11).

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"inline"}
%---
