%[text] # Air, wind and drag
%[text] The air carries the vehicle, slows it down and shakes it. This chapter derives the density of the air, the statistics of gusts and the drag of the airframe. Section 3 is a form: put in the numbers of a place and an airframe, run the page, and every result and plot below is computed for them.
%[text:tableOfContents]{"heading":"Contents"}
%%
%[text] ## 1. Conventions
%[text] The height $ h $ is positive upwards. The wind $ \\vec{w} $ is the velocity of the air over the ground, not the direction it comes from. The velocity of the vehicle through the air is $ \\vec{v}\_a = \\vec{v} - \\vec{w} $; its components along the axes of the body are $ v\_{a,x} $, $ v\_{a,y} $ and $ v\_{a,z} $.
%[text:table]
%[text] | Symbol | Meaning | Unit |
%[text] | --- | --- | --- |
%[text] | $ \\rho $, $ T $, $ p $ | density, temperature and pressure of the air | kg/m³, K, Pa |
%[text] | $ \\Gamma $, $ R\_a $, $ g $ | fall of the temperature with height, gas constant of air, gravity | K/m, J/(kg K), m/s² |
%[text] | $ W $, $ V $ | horizontal mean wind, speed of the vehicle against the mean wind | m/s |
%[text] | $ W\_{20} $ | horizontal mean wind at twenty feet, about six metres, above the ground | m/s |
%[text] | $ \\sigma\_{u,v,w} $, $ L\_{u,v,w} $ | standard deviation and length of the gusts: along the wind, across it, vertical | m/s, m |
%[text] | $ A\_x $, $ A\_y $, $ A\_z $ | drag areas, drag coefficient times area, along the body axes | m² |
%[text:table]
%%
%[text] ## 2. Assumptions
%[text] 1. The air is a dry ideal gas at rest in the vertical, and its temperature falls linearly with height.
%[text] 2. A gust is a fixed pattern in space that the vehicle flies through; gusts are random with a normal distribution.
%[text] 3. The drag of the airframe acts at the centre of mass and grows with the square of the speed. \
%%
%[text] ## 3. Parameters: the form
%[text] Replace `[]` by a number. An empty field keeps the value of this project. Mean wind and height of the gusts have no value in the project and are examples. An empty wind at twenty feet takes the mean wind.
project = home_setup();
p = environment_data(project, ...
    dT = [], ...      % K, difference to the standard temperature at sea level
    W = 5, ...        % m/s, horizontal mean wind
    W20 = [], ...     % m/s, wind at twenty feet, sets the strength of the gusts
    h = 10, ...       % m, height above the ground for the gusts
    m = [], ...       % kg, mass of the vehicle
    Ax = [], ...      % m^2, drag area, forward
    Ay = [], ...      % m^2, drag area, sideways
    Az = []);         % m^2, drag area, vertical
environment_parameters(p)
%%
%[text] ## 4. Theory
%[text] %[text:anchor:air_density] ### 4.1 Density of the air
%[text] The temperature at the height $ h $ above the sea is, with $ T\_s $ at sea level,
%[text]{"align":"center"} $ T = T\_s - \\Gamma\\,h, \\qquad T\_s = T\_0 + \\Delta T \\qquad (1) $
%[text] Every layer of air carries the weight of the air above it, and the gas law links pressure and density:
%[text]{"align":"center"} $ \\frac{dp}{dh} = -\\rho\\,g, \\qquad \\rho = \\frac{p}{R\_a\\,T} \\qquad (2) $
%[text] Together they give a differential equation for the pressure with the solution
%[text]{"align":"center"} $ \\rho = \\frac{p\_0}{R\_a T\_s} \\left( 1 - \\frac{\\Gamma h}{T\_s} \\right)^{\\frac{g}{R\_a \\Gamma} - 1} \\qquad (3) $
%[text] The thrust of a rotor is proportional to $ \\rho\\,\\omega^2 $ and its power to $ \\rho\\,\\omega^3 $. To carry the same weight in thinner air, both the speed and the power in hover have to grow by the same factor:
%[text]{"align":"center"} $ \\frac{\\omega}{\\omega\_0} = \\frac{P}{P\_0} = \\sqrt{\\frac{\\rho\_0}{\\rho}} \\qquad (4) $
%[text] ### 4.2 Size and length of the gusts
%[text] Near the ground the friction of the wind produces the turbulence, so it grows with the mean wind. The wind itself grows with height, so the rule names one: $ W\_{20} $ is the wind at twenty feet. With the height $ h $ above the ground and two empirical constants $ c\_0 $ and $ c\_1 $:
%[text]{"align":"center"} $ c = c\_0 + c\_1 h, \\qquad \\sigma\_w = \\frac{W\_{20}}{10}, \\qquad \\sigma\_u = \\sigma\_v = \\frac{\\sigma\_w}{c^{2/5}}, \\qquad L\_w = h, \\qquad L\_u = L\_v = \\frac{h}{c^{6/5}} \\qquad (5) $
%[text] ### 4.3 Two curves describe all gusts
%[text] How long does a gust last? The vehicle passes the length $ L $ in the time $ L/V $. The correlation of the wind now with the wind a time $ t $ later depends only on the ratio $ x = V t / L $:
%[text]{"align":"center"} $ r\_u(x) = e^{-x}, \\qquad r\_{v,w}(x) = e^{-x} \\left( 1 - \\frac{x}{2} \\right) \\qquad (6) $
%[text] The first curve holds for the gusts along the path through the air, the second for those across it, which must change sign because air that flows up somewhere flows down nearby. The model takes the direction of the mean wind in place of the path. In hover the two are the same; in fast flight across the wind the two horizontal curves change places in part.
%[text] The simulation makes such gusts from random numbers $ \\eta $ with a normal distribution, one per axis and step $ \\Delta t $. The lengths differ, so each axis has its own ratio $ \\delta\_u = V \\Delta t / L\_u $, $ \\delta\_v = V \\Delta t / L\_v $ and $ \\delta\_w = V \\Delta t / L\_w $. The gust along the wind is
%[text]{"align":"center"} $ s^{+} = e^{-\\delta\_u} s + \\sqrt{1 - e^{-2\\delta\_u}}\\;\\eta, \\qquad w\_u = \\sigma\_u\\,s \\qquad (7) $
%[text] The other two axes use a filter of second order, whose two time constants are equal: $ L\_v/V $ across the wind and $ L\_w/V $ for the vertical. With $ \\delta $ for the ratio of the axis and $ \\nu = \\eta/\\sqrt{\\delta} $:
%[text]{"align":"center"} $ s\_1^{+} = e^{-\\delta} s\_1 + (1 - e^{-\\delta})\\,\\nu, \\qquad s\_2^{+} = e^{-\\delta} s\_2 + \\delta\\,e^{-\\delta} s\_1 + (1 - e^{-\\delta} - \\delta\\,e^{-\\delta})\\,\\nu \\qquad (8) $
%[text]{"align":"center"} $ w\_{v,w} = \\sigma\_{v,w} \\left( \\sqrt{3}\\,s\_1 + (1 - \\sqrt{3})\\,s\_2 \\right) \\qquad (9) $
%[text] Equation (7) gives the first curve of (6) for every step. Equations (8) and (9) hold the random number during a step, so they give the second curve only when $ \\delta $ is much smaller than one. The simulation starts without a gust; the gusts reach their full strength only after a flown distance of a few lengths $ L $.
%[text] %[text:anchor:body_drag] ### 4.4 Drag of the airframe
%[text] The drag takes energy from the motion through the air. Each body axis has its own drag area, and the full speed multiplies all three:
%[text]{"align":"center"} $ \\vec{F}\_a = -\\frac{\\rho}{2}\\,\|\\vec{v}\_a\| \\left( A\_x v\_{a,x},\\; A\_y v\_{a,y},\\; A\_z v\_{a,z} \\right) \\qquad (10) $
%[text] The force and the velocity are written in the axes of the body. The force points exactly against the motion only when the axes along which the vehicle moves have the same area, for example along a single axis. Otherwise it leans towards the axis with the larger area.
%[text] A body that falls without thrust gets faster until the drag carries its weight. This final speed is
%[text]{"align":"center"} $ v\_\\infty = \\sqrt{\\frac{2\\,m\\,g}{\\rho\\,A\_z}} \\qquad (11) $
%[text] Measured in $ v\_\\infty $ and in the time $ v\_\\infty/g $, every body falls in the same way:
%[text]{"align":"center"} $ \\frac{v}{v\_\\infty} = \\tanh\\left( \\frac{g\\,t}{v\_\\infty} \\right) \\qquad (12) $
%[text] In level flight the thrust tilts by the angle $ \\varphi $ to overcome the drag. For level flight straight forward or sideways, with the drag area of that body axis, $ A = A\_x $ or $ A = A\_y $ and the drag of the rotors left out, the balance along the axis gives the speed at every tilt below a right angle, as long as the rotors can supply the thrust:
%[text]{"align":"center"} $ v(\\varphi) = \\sqrt{\\frac{2\\,m\\,g\\,\\tan\\varphi}{\\rho\\,A}} \\qquad (13) $
%%
%[text] ## 5. Results for the values of the form
environment_character(p)
%[text] The speed in level flight should be several times the mean wind, or the vehicle cannot hold its place in strong gusts.
%%
%[text] ## 6. Experiments
%[text] The theory curves come from the equations above. The circles are results of the simulation model. An agreement shows that the program solves the equations correctly; none of the experiments is a measurement.
%[text] ### 6.1 Density over the height
%[text] Left: equation (3). Right: the factor (4) for rotor speed and power in hover, compared with sea level at the same temperature offset.
density = environment_density(p);
%[text] The density falls almost in a straight line over the heights at which small vehicles fly. A warmer day acts like a greater height.
%%
%[text] ### 6.2 Correlation of the gusts
%[text] The model produces a long record of wind. Its correlation is compared with the two curves (6). Because the record has a finite length, the circles scatter around the theory.
gusts = environment_gusts(p);
%[text] The curves depend neither on the wind nor on the height. These two only set the size and the length of the gusts.
%%
%[text] ### 6.3 Free fall
%[text] The vehicle falls from rest without thrust. Theory: equation (12).
falling = environment_fall(p);
%[text] At first the vehicle falls freely, along the dotted line. After about twice the time $ v\_\\infty/g $ it has almost reached its final speed.
%%
%[text] ## 7. Range of validity
%[text] The density holds in the lower atmosphere, up to about 11 kilometres. The gusts hold near the ground, from a few metres to about three hundred metres, over open country; buildings and trees produce other patterns. A fixed pattern in space is a weak assumption in hover, where only the mean wind carries the gusts past the vehicle. The program can add a single gust of a given shape, which this chapter does not derive. The drag areas have to be measured or estimated for each airframe, and moments of the air on the airframe are left out.
%%
%[text] ## Appendix: where the equations are in the program
%[text:table]
%[text] | Equations | Block of the model | Function | Level |
%[text] | --- | --- | --- | --- |
%[text] | (3) | `vehicle/physics/air_density` | [airDensity](matlab:open_project_file('src/+env/airDensity.m')) | isaAltitude; constant at isaSeaLevel |
%[text] | (5) to (9) | `vehicle/wind_and_truth/wind`, `scenario/clock_and_wind_noise/wind_noise` | [drydenStep](matlab:open_project_file('src/+env/drydenStep.m')), [drydenParameters](matlab:open_project_file('src/+env/drydenParameters.m')), [windStep](matlab:open_project_file('src/+plant/windStep.m')) | dryden; mean wind only at steady |
%[text] | single gust, not derived here | `vehicle/wind_and_truth/wind` | [discreteGustStep](matlab:open_project_file('src/+env/discreteGustStep.m')), [gustMagnitude](matlab:open_project_file('src/+env/gustMagnitude.m')) | dryden, when a gust is set |
%[text] | $ \\vec{v}\_a $ | `vehicle/physics/rotor_environment_step` | [rotorEnvironment](matlab:open_project_file('src/+plant/rotorEnvironment.m')) | all |
%[text] | (10) | `vehicle/physics/body_aero` | [bodyDrag](matlab:open_project_file('src/+aero/bodyDrag.m')) | quadraticDrag; zero at none |
%[text:table]
%[text] The program uses at least one tenth of a metre per second for $ V $, and in (5) it holds the height inside the range of section 7.

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"inline"}
%---
