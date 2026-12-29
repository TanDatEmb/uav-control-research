%[text] # Measured signals, takeoff and landing
%[text] Before and after the controllers stand three smaller tasks: to prepare the signals they read, to bring the vehicle safely off the ground, and to notice that it has landed. This chapter derives the filters and their delay, the takeoff ramp and the conditions for a landing. Section 3 is a form: put in your numbers, run the page, and every result and plot below is computed for them.
%[text:tableOfContents]{"heading":"Contents"}
%%
%[text] ## 1. Conventions
%[text] The vertical axis points down, so a climb has a negative velocity; the climb speed $ v\_{up} $ itself is given as a positive number. Thrust requests have no unit, one stands for full thrust and $ \\bar{T}\_h $ for hover. The time $ t $ starts with the event that each section names.
%[text:table]
%[text] | Symbol | Meaning | Unit |
%[text] | --- | --- | --- |
%[text] | $ \\vec{f} $ | specific force: what an accelerometer measures, body frame | m/s² |
%[text] | $ f\_c $, $ f\_d $ | cutoff frequency of the filter for the rate, for the angular acceleration | Hz |
%[text] | $ \\Delta t $ | time between two samples | s |
%[text] | $ t\_{spool} $, $ t\_{ramp} $ | time at idle, duration of the takeoff ramp | s |
%[text] | $ v\_{max} $, $ v\_{land} $ | largest climb speed, speed of the landing | m/s |
%[text] | $ P\_v $, $ I\_v $ | proportional and integral gain of the vertical velocity loop | 1/s, 1/s² |
%[text] | $ x\_I $ | integral part of this loop, positive upwards | m/s² |
%[text] | $ a\_r $, $ \\beta $ | slope of the ramp, short form in (8) | m/s², m/s³ |
%[text] | $ t\_c $ | time for which a condition has to hold | s |
%[text:table]
%%
%[text] ## 2. Assumptions
%[text] 1. The state of the vehicle is known without noise. The filters are included because their delay matters for the control.
%[text] 2. During takeoff and landing the vehicle is level. \
%%
%[text] ## 3. Parameters: the form
%[text] Replace `[]` by a number. An empty field keeps the value of this project.
[project, gains] = home_setup();
c = mission_data(project, gains, ...
    fc = [], ...      % Hz, cutoff for the rate
    fd = [], ...      % Hz, cutoff for the angular acceleration
    tspool = [], ...  % s, time at idle
    tramp = [], ...   % s, duration of the takeoff ramp
    vmax = [], ...    % m/s, largest climb speed
    Pv = [], ...      % 1/s, gain of the vertical velocity loop
    Iv = [], ...      % 1/s^2, integral gain of the vertical velocity loop
    vland = []);      % m/s, speed of the landing
mission_parameters(c)
%%
%[text] ## 4. Theory
%[text] %[text:anchor:estimator] ### 4.1 What an accelerometer measures
%[text] An accelerometer does not feel gravity, only the forces that act on its housing. With the acceleration $ \\vec{a} $ in the world frame and the rotation matrix $ R $ of the attitude,
%[text]{"align":"center"} $ \\vec{f} = R^T\\,(\\vec{a} - g\\,\\hat{e}\_z) \\qquad (1) $
%[text] At rest on the ground and in hover it shows one $ g $ upwards. In free fall it shows zero, which section 4.5 uses.
%[text] ### 4.2 Filters and their delay
%[text] A low-pass filter removes noise above its cutoff frequency and delays everything below it. The rate passes a filter of second order without overshoot in its frequency response, the angular acceleration one of first order:
%[text]{"align":"center"} $ \\frac{\\hat{\\omega}}{\\omega} = \\frac{\\Omega\_c^2}{s^2 + \\sqrt{2}\\,\\Omega\_c\\,s + \\Omega\_c^2}, \\qquad \\frac{\\hat{\\alpha}}{\\alpha} = \\frac{\\Omega\_d}{s + \\Omega\_d}, \\qquad \\Omega\_{c,d} = 2\\pi f\_{c,d} \\qquad (2) $
%[text] A signal that changes slowly comes out later by
%[text]{"align":"center"} $ t\_\\omega = \\frac{\\sqrt{2}}{2\\pi f\_c}, \\qquad t\_\\alpha = \\frac{1}{2\\pi f\_d} \\qquad (3) $
%[text] For the rate controller this delay adds to the time constant of the motors. A lower cutoff gives cleaner signals and forces smaller gains.
%[text] In discrete time, with $ \\gamma = \\tan(\\pi f\_c \\Delta t) $ and $ n = 1 + \\sqrt{2}\\,\\gamma + \\gamma^2 $, the filter for the rate is
%[text]{"align":"center"} $ \\hat{\\omega}\_k = \\frac{\\gamma^2 (\\omega\_k + 2\\,\\omega\_{k-1} + \\omega\_{k-2}) - 2\\,(\\gamma^2 - 1)\\,\\hat{\\omega}\_{k-1} - (1 - \\sqrt{2}\\,\\gamma + \\gamma^2)\\,\\hat{\\omega}\_{k-2}}{n} \\qquad (4) $
%[text] and the filter for the angular acceleration is $ \\hat{\\alpha}\_k = \\hat{\\alpha}\_{k-1} + \\frac{\\Delta t}{t\_\\alpha + \\Delta t}\\,(\\alpha\_k - \\hat{\\alpha}\_{k-1}) $. Both follow (2) closely when the cutoff is far below the sampling frequency.
%[text] %[text:anchor:sequencer] ### 4.3 The course of a flight
%[text] A flight is a list of phases, each with an end time $ t\_j $ and an offset $ \\Delta\\vec{p}\_j $ from the starting point:
%[text]{"align":"center"} $ \\vec{p}\_{sp}(t) = \\vec{p}\_{home} + \\Delta\\vec{p}\_j \\quad \\mathrm{for} \\quad t\_{j-1} \\le t \< t\_j \\qquad (5) $
%[text] In the last phase the vehicle lands. The height then has no setpoint any more; instead the vehicle sinks with the constant speed $ v\_{land} $ until the ground stops it. When the landing has been confirmed for a set time, the motors stop.
%[text] %[text:anchor:takeoff] ### 4.4 Takeoff ramp
%[text] On the ground, a controller that asks for height would jump to full thrust. The limit of the climb speed is therefore opened slowly. The thrust request at the climb limit $ v\_{up} $ is, for a vehicle at rest,
%[text]{"align":"center"} $ \\frac{\\bar{T}}{\\bar{T}\_h} = 1 + \\frac{P\_v\\,v\_{up} + x\_I}{g}, \\qquad \\dot{x}\_I = I\_v\\,v\_{up} \\qquad (6) $
%[text] With an empty integral part it is zero for $ v\_{up} = -g/P\_v $. The ramp starts there and ends at the largest climb speed:
%[text]{"align":"center"} $ v\_{up}(t) = -\\frac{g}{P\_v} + \\frac{t}{t\_{ramp}} \\left( v\_{max} + \\frac{g}{P\_v} \\right) \\qquad (7) $
%[text] The vehicle leaves the ground when the thrust equals the weight, that is when $ P\_v\\,v\_{up} + x\_I = 0 $. While $ v\_{up} $ is still negative, the integral part grows downwards and has to be overcome as well. With the slope $ a\_r = (v\_{max} + g/P\_v)/t\_{ramp} $ of (7) and $ \\beta = P\_v\\,a\_r - I\_v\\,g/P\_v $, (6) is a quadratic equation in the time after the start of the ramp, with the solution
%[text]{"align":"center"} $ t\_{lift} = \\frac{2\\,g}{\\beta + \\sqrt{\\beta^2 + 2\\,I\_v\\,a\_r\\,g}} \\qquad (8) $
%[text] It holds for $ \\beta \\ge 0 $, or the thrust would first stay at its least value, practically zero, where the integral part is held, and for $ t\_{lift} \\le t\_{ramp} $. The wanted height must be large enough that the height controller asks for more than $ v\_{up}(t\_{lift}) $; for a very low height the vehicle lifts off later. Without the integral part it is $ t\_{ramp}/(1 + P\_v v\_{max}/g) $, the moment when $ v\_{up} $ passes zero. The mass does not appear: the ramp suits every vehicle whose hover thrust $ \\bar{T}\_h $ is right. Before the ramp the motors idle for the time $ t\_{spool} $, so that all of them turn when the thrust starts to grow.
%[text] %[text:anchor:land_detector] ### 4.5 Noticing the ground
%[text] A vehicle that is asked to sink and does not sink stands on something. The decision is made in three steps, each of which has to be true for the time $ t\_c $ before the next one counts:
%[text] 1. Contact: a descent is asked for, the thrust is low, and the vehicle moves neither vertically nor sideways.
%[text] 2. Probably landed: contact, the thrust has fallen almost to its minimum, the vehicle does not roll or pitch, and it is not in free fall.
%[text] 3. Landed: step 2 has lasted for $ t\_c $ as well. \
%[text] In step 1, thrust counts as low below a share $ c\_T $ of the way from the least thrust $ \\bar{T}\_{min} $ to the hover thrust:
%[text]{"align":"center"} $ \\bar{T} \\le \\bar{T}\_{min} + c\_T\\,(\\bar{T}\_h - \\bar{T}\_{min}) \\qquad (9) $
%[text] Free fall is recognised by (1): the specific force is close to zero. This test is a second line of defence: a vehicle whose motors have failed in the air soon moves too fast to pass step 1. Because the times add up, a landing is confirmed at the earliest after
%[text]{"align":"center"} $ t\_{landed} = 3\\,t\_c \\qquad (10) $
%[text] A single false signal therefore cannot stop the motors in the air.
%[text] %[text:anchor:hover_thrust_estimator] ### 4.6 Learning the hover thrust
%[text] The hover thrust $ \\bar{T}\_h $ depends on mass, air density and battery, so a value set before the flight is only a first guess. In flight it can be learned: the thrust $ \\bar{T} $ that the motors were able to give of the request, turned to the vertical, and the measured upward acceleration $ a $ belong together through
%[text]{"align":"center"} $ a = g \\left( \\frac{\\bar{T}}{\\bar{T}\_h} - 1 \\right) \\qquad (11) $
%[text] A Kalman filter with the single state $ \\bar{T}\_h $ compares both sides. With the variance $ P $ of the estimate, which grows by a small amount in every step, the variance $ R $ of the acceleration and the slope $ H = -g\\,\\bar{T}/\\bar{T}\_h^2 $ of (11), each measurement corrects the estimate and its variance by
%[text]{"align":"center"} $ \\bar{T}\_h \\leftarrow \\bar{T}\_h + K \\left( a - g\\,\\frac{\\bar{T}}{\\bar{T}\_h} + g \\right), \\qquad K = \\frac{P H}{H^2 P + R}, \\qquad P \\leftarrow (1 - K H)\\,P \\qquad (12) $
%[text] A large $ P $ at the start makes the first corrections large; once $ P $ is small, the estimate follows only slow changes. The controllers use it after it has proved consistent for some time, and the set value until then.
%%
%[text] ## 5. Results for the values of the form
mission_character(c)
%[text] The delays of the filters should be clearly shorter than the time constant of the motors, otherwise they and not the motors limit the control.
%%
%[text] ## 6. Experiments
%[text] The lines are the equations above, the circles the functions of the program. An agreement shows that the program solves the equations correctly; none of the experiments is a measurement.
%[text] ### 6.1 A jump behind the filters
%[text] Rate and angular acceleration jump from zero to one at the time zero. Theory: the step response of (2) for the rate, and of the discrete filter for the angular acceleration. The small differences of the rate at the start come from the finite time between two samples.
filters = mission_filters(c);
%[text] The curves reach their final value only after a few delays (3).
%%
%[text] ### 6.2 From arming to flight
%[text] The motors are armed at the time zero, and the target lies above the vehicle. Left: the limit of the climb speed, theory (7). Right: the thrust request (6) that belongs to it, compared with hover, up to the lift-off.
takeoff = mission_takeoff(c);
%[text] The dotted line marks the moment (8) after the time at idle: the thrust equals the weight and the vehicle lifts off.
%%
%[text] ### 6.3 Touchdown
%[text] The vehicle sinks with $ v\_{land} $ and stands still from the time zero on; the thrust then falls to its minimum at once.
touchdown = mission_touchdown(c);
%[text] The three steps follow one after the other. The dotted line is the time (10).
%%
%[text] ## 7. Range of validity
%[text] The delays (3) hold for signals that change slowly compared with the cutoff. The time (8) assumes that the vehicle does not stick to the ground and that $ \\bar{T}\_h $ is right; with too small a value it lifts off later. The landing is recognised on firm ground. On a slope, in strong wind or on a moving platform one of the conditions may fail, and the vehicle then keeps its motors running.
%%
%[text] ## Appendix: where the equations are in the program
%[text:table]
%[text] | Equations | Block of the model | Function |
%[text] | --- | --- | --- |
%[text] | (1), (2), (4) | `flight_stack/estimator/estimator` | [truthToEstimate](matlab:open_project_file('src/+estimator/truthToEstimate.m')) |
%[text] | (5) | `flight_stack/mode_and_mission/flight_sequencer` | [flightSequencer](matlab:open_project_file('src/+ctrl/flightSequencer.m')) |
%[text] | setpoints of flights that start in the air | `flight_stack/attitude_loop/attitude_timeline` | [airTrajectory](matlab:open_project_file('src/+models/airTrajectory.m')), [airAttitude](matlab:open_project_file('src/+models/airAttitude.m')) |
%[text] | (7) | `flight_stack/position_loop/takeoff` | [takeoffStep](matlab:open_project_file('src/+ctrl/takeoffStep.m')) |
%[text] | (9), three steps | `flight_stack/mode_and_mission/land_detector` | [landDetector](matlab:open_project_file('src/+ctrl/landDetector.m')) |
%[text] | (11), (12) | `flight_stack/mode_and_mission/hover_thrust_estimator` | [hoverThrustEstimator](matlab:open_project_file('src/+ctrl/hoverThrustEstimator.m')) |
%[text:table]
%[text] The filters can be switched off. The program then hands the true signals to the controllers.

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"inline"}
%---
