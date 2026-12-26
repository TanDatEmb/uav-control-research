%[text] # Air, wind, drag and battery
%[text] The air carries the vehicle, slows it down and shakes it; the battery feeds the motors. This chapter derives the density of the air, the statistics of gusts, the drag of the airframe and the voltage of the battery. Section 3 is a form: put in the numbers of a place, an airframe and a battery, run the page, and every result and plot below is computed for them.
%[text:tableOfContents]{"heading":"Contents"}
%%
%[text] ## 1. Conventions
%[text] The height $ h $ is positive upwards. The wind $ \\vec{w} $ is the velocity of the air over the ground, not the direction it comes from. The velocity of the vehicle through the air is $ \\vec{v}\_a = \\vec{v} - \\vec{w} $. A discharge current $ i $ is positive.
%[text:table]
%[text] | Symbol | Meaning | Unit |
%[text] | --- | --- | --- |
%[text] | $ \\rho $, $ T $, $ p $ | density, temperature and pressure of the air | kg/m³, K, Pa |
%[text] | $ \\Gamma $, $ R\_a $, $ g $ | fall of the temperature with height, gas constant of air, gravity | K/m, J/(kg K), m/s² |
%[text] | $ W $, $ V $ | horizontal mean wind, speed of the vehicle against the mean wind | m/s |
%[text] | $ \\sigma\_{u,v,w} $, $ L\_{u,v,w} $ | standard deviation and length of the gusts: along the wind, across it, vertical | m/s, m |
%[text] | $ A\_x $, $ A\_y $, $ A\_z $ | drag areas, drag coefficient times area, along the body axes | m² |
%[text] | $ S $ | state of charge, one for full | 1 |
%[text] | $ N\_s $, $ N\_p $, $ C $ | cells in series, in parallel, capacity of a cell | 1, 1, A h |
%[text] | $ U(S) $ | voltage of a cell without load | V |
%[text:table]
%%
%[text] ## 2. Assumptions
%[text] 1. The air is a dry ideal gas at rest in the vertical, and its temperature falls linearly with height.
%[text] 2. A gust is a fixed pattern in space that the vehicle flies through; gusts are random with a normal distribution.
%[text] 3. The drag of the airframe acts at the centre of mass and grows with the square of the speed.
%[text] 4. All cells of the battery are equal, and their temperature is constant. \
%%
%[text] ## 3. Parameters: the form
%[text] Replace `[]` by a number. An empty field keeps the value of this project. Mean wind and height of the gusts have no value in the project and are examples. The voltage curve $ U(S) $ of a cell is taken from the project.
project = home_setup();
p = environment_data(project, ...
    dT = [], ...      % K, difference to the standard temperature at sea level
    W = 5, ...        % m/s, horizontal mean wind
    h = 10, ...       % m, height above the ground for the gusts
    m = [], ...       % kg, mass of the vehicle
    Ax = [], ...      % m^2, drag area, forward
    Ay = [], ...      % m^2, drag area, sideways
    Az = [], ...      % m^2, drag area, vertical
    Ns = [], ...      % 1, cells in series
    Np = [], ...      % 1, cells in parallel
    C = [], ...       % A h, capacity of a cell
    Rc = [], ...      % ohm, resistance of a cell
    Rw = [], ...      % ohm, resistance of the wires
    R1 = [], ...      % ohm, slow part of the resistance of a cell
    tau1 = []);       % s, time constant of the slow part
environment_parameters(p, "air")
environment_parameters(p, "battery")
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
%[text] Near the ground the friction of the wind produces the turbulence, so it grows with the mean wind. With the height $ h $ above the ground and two empirical constants $ c\_0 $ and $ c\_1 $:
%[text]{"align":"center"} $ c = c\_0 + c\_1 h, \\qquad \\sigma\_w = \\frac{W}{10}, \\qquad \\sigma\_u = \\sigma\_v = \\frac{\\sigma\_w}{c^{2/5}}, \\qquad L\_w = h, \\qquad L\_u = L\_v = \\frac{h}{c^{6/5}} \\qquad (5) $
%[text] ### 4.3 Two curves describe all gusts
%[text] How long does a gust last? The vehicle passes the length $ L $ in the time $ L/V $. The correlation of the wind now with the wind a time $ t $ later depends only on the ratio $ x = V t / L $:
%[text]{"align":"center"} $ r\_u(x) = e^{-x}, \\qquad r\_{v,w}(x) = e^{-x} \\left( 1 - \\frac{x}{2} \\right) \\qquad (6) $
%[text] The first curve holds for the gusts along the mean wind, the second for those across it, which must change sign because air that flows up somewhere flows down nearby.
%[text] The simulation makes such gusts from random numbers $ \\eta $ with a normal distribution, one per axis and step $ \\Delta t $. With $ \\delta = V \\Delta t / L $ the gust along the wind is
%[text]{"align":"center"} $ s^{+} = e^{-\\delta} s + \\sqrt{1 - e^{-2\\delta}}\\;\\eta, \\qquad w\_u = \\sigma\_u\\,s \\qquad (7) $
%[text] The other two axes use a filter of second order with the same time constant. With $ \\nu = \\eta/\\sqrt{\\delta} $:
%[text]{"align":"center"} $ s\_1^{+} = e^{-\\delta} s\_1 + (1 - e^{-\\delta})\\,\\nu, \\qquad s\_2^{+} = e^{-\\delta} s\_2 + \\delta\\,e^{-\\delta} s\_1 + (1 - e^{-\\delta} - \\delta\\,e^{-\\delta})\\,\\nu \\qquad (8) $
%[text]{"align":"center"} $ w\_{v,w} = \\sigma\_{v,w} \\left( \\sqrt{3}\\,s\_1 + (1 - \\sqrt{3})\\,s\_2 \\right) \\qquad (9) $
%[text] %[text:anchor:body_drag] ### 4.4 Drag of the airframe
%[text] The drag points against the motion through the air. Each body axis has its own drag area, and the full speed multiplies all three:
%[text]{"align":"center"} $ \\vec{F}\_a = -\\frac{\\rho}{2}\\,\|\\vec{v}\_a\| \\left( A\_x v\_{a,x},\\; A\_y v\_{a,y},\\; A\_z v\_{a,z} \\right) \\qquad (10) $
%[text] A body that falls without thrust gets faster until the drag carries its weight. This final speed is
%[text]{"align":"center"} $ v\_\\infty = \\sqrt{\\frac{2\\,m\\,g}{\\rho\\,A\_z}} \\qquad (11) $
%[text] Measured in $ v\_\\infty $ and in the time $ v\_\\infty/g $, every body falls in the same way:
%[text]{"align":"center"} $ \\frac{v}{v\_\\infty} = \\tanh\\left( \\frac{g\\,t}{v\_\\infty} \\right) \\qquad (12) $
%[text] In level flight the thrust tilts by the angle $ \\varphi $ to overcome the drag. With the drag area $ A $ in the direction of flight, small enough angles and the drag of the rotors left out, the speed is
%[text]{"align":"center"} $ v(\\varphi) = \\sqrt{\\frac{2\\,m\\,g\\,\\tan\\varphi}{\\rho\\,A}} \\qquad (13) $
%[text] %[text:anchor:battery] ### 4.5 Voltage of the battery
%[text] The voltage without load depends on the charge. A current lowers it at once by the resistance $ R $ of cells and wires, and then more slowly by a voltage $ V\_1 $ that builds up inside the cells:
%[text]{"align":"center"} $ V = N\_s\\,U(S) - R\\,i - V\_1, \\qquad R = \\frac{N\_s}{N\_p}\\,R\_c + R\_w \\qquad (14) $
%[text]{"align":"center"} $ \\dot{S} = -\\frac{i}{3600\\,N\_p\\,C}, \\qquad \\tau\_1 \\dot{V}\_1 = \\frac{N\_s}{N\_p}\\,R\_1\\,i - V\_1 \\qquad (15) $
%[text] The number 3600 converts hours into seconds. For a constant current from rest the solution is
%[text]{"align":"center"} $ V(t) = N\_s\\,U\\left( S\_0 - \\frac{i\\,t}{3600\\,N\_p\\,C} \\right) - R\\,i - \\frac{N\_s}{N\_p}\\,R\_1\\,i \\left( 1 - e^{-t/\\tau\_1} \\right) \\qquad (16) $
%[text] A battery cannot deliver any power that is asked for. The product $ V i $ is largest when half of the voltage is lost inside; with $ R\_\\Sigma = R + R\_1 N\_s/N\_p $ for a lasting load:
%[text]{"align":"center"} $ P\_{max} = \\frac{(N\_s\\,U)^2}{4\\,R\_\\Sigma} \\qquad (17) $
%[text] ### 4.6 Battery and motors in a loop
%[text] The current of the motors depends on the voltage, and the voltage on the current. The simulation breaks this circle with the current of the step before. An error then returns after each step, multiplied by the resistance of the battery and by the slope of the current over the voltage. For $ N $ motors with the winding resistance $ R\_m $ and speed controllers with the efficiency $ \\eta\_e $, the slope is at most $ N/(\\eta\_e R\_m) $. The error dies out if
%[text]{"align":"center"} $ \\frac{N\\,R}{\\eta\_e\\,R\_m} \< 1 \\qquad (18) $
%%
%[text] ## 5. Results for the values of the form
environment_character(p)
%[text] The loop gain (18) has to stay below one. The largest power should be several times the power in hover, or the voltage breaks down in a fast climb.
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
%[text] ### 6.4 A load on the battery
%[text] A constant current flows for five time constants $ \\tau\_1 $ and is then switched off. It is chosen so that the voltage drops by about a tenth. Theory: equation (16), and the recovery with the same time constant.
loaded = environment_battery(p);
%[text] The jumps at the start and at the end are $ R\\,i $; the curved parts come from $ V\_1 $. What does not come back after the load is the charge that was taken out.
%%
%[text] ## 7. Range of validity
%[text] The density holds in the lower atmosphere, up to about 11 kilometres. The gusts hold near the ground, from a few metres to about three hundred metres, over open country; buildings and trees produce other patterns. The drag areas have to be measured or estimated for each airframe, and moments of the air on the airframe are left out. The battery is described for one temperature and for a healthy cell; cold and age raise the resistance, and close to empty the voltage falls faster than any simple curve predicts.
%%
%[text] ## Appendix: where the equations are in the program
%[text:table]
%[text] | Equations | Block of the model | Function | Level |
%[text] | --- | --- | --- | --- |
%[text] | (3) | `vehicle/physics/air_density` | [airDensity](../../src/+env/airDensity.m) | isaAltitude; constant at isaSeaLevel |
%[text] | (5) to (9) | `vehicle/wind_and_truth/wind`, `scenario/clock_and_wind_noise/wind_noise` | [drydenStep](../../src/+env/drydenStep.m), [drydenParameters](../../src/+env/drydenParameters.m), [windStep](../../src/+plant/windStep.m) | dryden; mean wind only at steady |
%[text] | $ \\vec{v}\_a $ | `vehicle/physics/rotor_environment_step` | [rotorEnvironment](../../src/+plant/rotorEnvironment.m) | all |
%[text] | (10) | `vehicle/physics/body_aero` | [bodyDrag](../../src/+aero/bodyDrag.m) | quadraticDrag; zero at none |
%[text] | (14), (15) | `vehicle/physics/battery` | [batteryStep](../../src/+power/batteryStep.m), [openCircuitVoltage](../../src/+power/openCircuitVoltage.m) | thevenin; without the slow part at rint; constant voltage at idealSource |
%[text] | sum of the currents | `vehicle/physics/battery_current_sum` | [batteryCurrentSum](../../src/+propulsion/batteryCurrentSum.m) | all |
%[text:table]

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"inline"}
%---
