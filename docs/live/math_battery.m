%[text] # Battery
%[text] A battery is not a constant source of voltage. Its voltage falls as it empties, drops under load and recovers slowly afterwards. This chapter derives these effects for any battery, the largest power that it can deliver and what happens when it feeds motors. Section 3 is a form: put in the numbers of a battery, run the page, and every result and plot below is computed for it.
%[text:tableOfContents]{"heading":"Contents"}
%%
%[text] ## 1. Conventions
%[text] A current $ i\_{pack} > 0 $ discharges the battery, $ i\_{pack} < 0 $ charges it. A dot marks the derivative with respect to time. $ V\_{oc} $ is the voltage of one cell without load, often written OCV over SOC; the voltages $ V\_{bus} $, $ V\_0 $ and $ V\_1 $ belong to the whole battery. All equations hold in SI units, except the capacity, which is given in ampere hours as usual.
%[text:table]
%[text] | Symbol | Meaning | Unit |
%[text] | --- | --- | --- |
%[text] | $ S $, $ S\_0 $ | state of charge, one for full; value at the start | 1 |
%[text] | $ N\_s $, $ N\_p $, $ Q\_n $ | cells in series, in parallel, capacity of a cell | 1, 1, A h |
%[text] | $ V\_{oc}(S) $, $ V\_0 $ | voltage without load of a cell, of the battery | V |
%[text] | $ V\_{bus} $, $ i\_{pack} $, $ P $ | voltage at the terminals, current, power delivered | V, A, W |
%[text] | $ R\_0 $, $ R\_w $, $ R\_{pack} $ | resistance of a cell, of the wires, of the battery | Ω |
%[text] | $ R\_1 $, $ \\tau\_1 $, $ V\_1 $ | slow part of the resistance of a cell, its time constant, its voltage in the battery | Ω, s, V |
%[text] | $ R\_\\Sigma $ | resistance of the battery for a lasting load | Ω |
%[text] | $ N $, $ R\_m $, $ K\_t $, $ \\omega $ | number of motors; winding resistance, motor constant and speed of one motor | 1, Ω, V s/rad, rad/s |
%[text:table]
%%
%[text] ## 2. Assumptions
%[text] 1. All cells are equal and carry the same share of the current.
%[text] 2. The voltage without load depends only on the state of charge, not on whether the battery was charged or discharged before.
%[text] 3. No charge is lost: what flows in can flow out again.
%[text] 4. The resistances and the time constant do not change with charge, temperature or age.
%[text] 5. One slow process inside the cell is enough to describe its recovery. \
%%
%[text] ## 3. Parameters: the form
%[text] Replace `[]` by a number, for the voltage curve by two rows of numbers. An empty field keeps the value of this project. The resistances, the time constant and the voltage curve of the project are estimates for a typical lithium polymer cell and not measurements of a real battery. The power $ P $ is the load of the experiments; an empty field takes the power that the motors of the project need in hover.
project = home_setup();
p = battery_data(project, ...
    Ns = [], ...      % 1, cells in series
    Np = [], ...      % 1, cells in parallel
    Qn = [], ...      % A h, capacity of a cell
    S0 = [], ...      % 1, state of charge at the start
    R0 = [], ...      % ohm, resistance of a cell
    Rw = [], ...      % ohm, resistance of the wires
    R1 = [], ...      % ohm, slow part of the resistance of a cell
    tau1 = [], ...    % s, time constant of the slow part
    Vbus = [], ...    % V, voltage of the constant source, level 0
    S = [], ...       % 1, points of the voltage curve, rising from 0 to 1
    Voc = [], ...     % V, voltage of a cell at these points
    P = [], ...       % W, power of the load
    N = [], ...       % 1, number of motors
    Rm = []);         % ohm, winding resistance of a motor
battery_parameters(p)
%%
%[text] ## 4. Theory
%[text] %[text:anchor:battery] ### 4.1 Charge and energy
%[text] The current empties the cells. The number 3600 converts hours into seconds:
%[text]{"align":"center"} $ \\dot{S} = -\\frac{i\_{pack}}{3600\\,N\_p\\,Q\_n} \\qquad (1) $
%[text] Cells in series add their voltages, so the battery without load has the voltage
%[text]{"align":"center"} $ V\_0 = N\_s\\,V\_{oc}(S) \\qquad (2) $
%[text] The stored energy is the charge times the voltage, summed over the discharge:
%[text]{"align":"center"} $ E = 3600\\,N\_s\\,N\_p\\,Q\_n \\int\_0^{S\_0} V\_{oc}(S)\\,dS \\qquad (3) $
%[text] The curve $ V\_{oc}(S) $ is a property of the chemistry of the cell. For lithium cells it is flat over most of the range and falls steeply near empty.
battery_cell(p)
%[text] **Figure 1.** Voltage of a cell without load over the state of charge. The dots are the points of the form, with straight lines between them.
%%
%[text] ### 4.2 Voltage under load
%[text] A current through the cells and wires loses voltage in their resistance at once:
%[text]{"align":"center"} $ V\_{bus} = V\_0 - R\_{pack}\\,i\_{pack}, \\qquad R\_{pack} = \\frac{N\_s}{N\_p}\\,R\_0 + R\_w \\qquad (4) $
%[text] Cells in parallel share the current, so they lower the resistance. The wires carry the full current.
%[text] ### 4.3 The slow part
%[text] Inside the cell the ions need time to follow the current. Their delay acts like a second resistance with a capacitor beside it, whose voltage $ V\_1 $ builds up with the time constant $ \\tau\_1 $:
%[text]{"align":"center"} $ V\_{bus} = V\_0 - R\_{pack}\\,i\_{pack} - V\_1, \\qquad \\tau\_1 \\dot{V}\_1 = \\frac{N\_s}{N\_p}\\,R\_1\\,i\_{pack} - V\_1 \\qquad (5) $
%[text] For a constant current from rest, (1) and (5) have the solution
%[text]{"align":"center"} $ V\_{bus}(t) = N\_s\\,V\_{oc}\\left( S\_0 - \\frac{i\_{pack}\\,t}{3600\\,N\_p\\,Q\_n} \\right) - R\_{pack}\\,i\_{pack} - \\frac{N\_s}{N\_p}\\,R\_1\\,i\_{pack} \\left( 1 - e^{-t/\\tau\_1} \\right) \\qquad (6) $
%[text] The equation for $ V\_1 $ is linear. The response to a current that changes in steps is therefore the sum of the responses to each step. A load that lasts much longer than $ \\tau\_1 $ feels the resistance
%[text]{"align":"center"} $ R\_\\Sigma = R\_{pack} + \\frac{N\_s}{N\_p}\\,R\_1 \\qquad (7) $
%[text] ### 4.4 Three levels of detail
%[text] Not every question needs all of these effects. Three levels are in use:
%[text] - **Level 0:** a constant voltage. The battery never empties and never drops.
%[text] - **Level 1:** equations (1), (2) and (4). The voltage follows charge and current at once.
%[text] - **Level 2:** equations (1), (2) and (5). The slow part is added. \
%[text] ### 4.5 The largest power
%[text] Speed controllers of motors ask for a power, not for a current. With $ P = V\_{bus} i\_{pack} $ and a lasting load, (5) and (7) give a quadratic equation for the current:
%[text]{"align":"center"} $ i\_{pack} = \\frac{V\_0 - \\sqrt{V\_0^2 - 4\\,R\_\\Sigma\\,P}}{2\\,R\_\\Sigma} \\qquad (8) $
%[text] The other root of the equation needs more current for the same power and is of no use. A solution exists only up to a largest power. There, half of the voltage is lost inside the battery:
%[text]{"align":"center"} $ P\_{max} = \\frac{V\_0^2}{4\\,R\_\\Sigma} \\qquad (9) $
%[text] Measured in $ V\_0 $ and $ P\_{max} $, the voltage follows the same curve for all batteries. It is also the share of the energy that reaches the load; the rest heats the battery:
%[text]{"align":"center"} $ \\frac{V\_{bus}}{V\_0} = \\frac{1}{2} \\left( 1 + \\sqrt{1 - \\frac{P}{P\_{max}}} \\right) \\qquad (10) $
battery_universal(p)
%[text] **Figure 2.** Voltage (10) over the power, for every battery. The circle marks the load of the form.
%%
%[text] ### 4.6 How long the charge lasts
%[text] With the constant current of (8), equation (1) empties the battery after
%[text]{"align":"center"} $ t\_{end} = \\frac{3600\\,N\_p\\,Q\_n\\,S\_0}{i\_{pack}} \\qquad (11) $
%[text] A constant power empties the battery sooner if the discharge lasts much longer than $ \\tau\_1 $: as the voltage falls, the same power needs more current. A flight also has to end before the battery is empty.
%[text] ### 4.7 Battery and motors in a loop
%[text] The current of the motors depends on the voltage, and the voltage on the current. A motor at full duty takes the current $ (V\_{bus} - K\_t\\,\\omega)/R\_m $. An error $ \\varepsilon $ of the voltage therefore changes the current of all $ N $ motors by $ N \\varepsilon / R\_m $, and this current changes the voltage by (4). The simulation breaks the circle with the current of the step before. After each step the error is multiplied by the same factor:
%[text]{"align":"center"} $ \\varepsilon^{+} = -G\\,\\varepsilon, \\qquad G = \\frac{N\\,R\_{pack}}{R\_m} \\qquad (12) $
%[text] The error dies out only if $ G < 1 $. At a smaller duty $ d $ that is held, the factor is smaller by $ d^2 $, so full duty is the worst case. While the motor drives below full duty, a speed controller that adapts the duty to the voltage makes it smaller still and turns its sign around. A speed controller that loses power itself makes $ G $ larger, by the inverse of its efficiency. The limit belongs to the calculation and not to the real battery, where current and voltage settle together.
%%
%[text] ## 5. Results for the battery of the form
battery_character(p)
%[text] Two checks show whether the battery fits its load. The largest power should be several times the power of the load, or the voltage breaks down when the vehicle climbs or accelerates. The loop gain $ G $ has to stay below one.
%%
%[text] ## 6. Experiments
%[text] The lines are the equations above, the circles results of the program. An agreement shows that the program solves the equations correctly; none of the experiments is a measurement.
%[text] ### 6.1 Discharge
%[text] The battery is emptied with the constant current (8). Theory: equation (6) for level 2, and without its last part for level 1.
discharge = battery_discharge(p);
%[text] The voltage follows the curve of figure 1, lowered by the resistance. Level 0 stays at its constant voltage and knows no end. The program does not stop levels 1 and 2 at $ S = 0 $ either: below it the voltage of a cell without load stays at $ V\_{oc}(0) $, so results from there on have no meaning. Levels 1 and 2 differ by the slow part, which grows to $ (R\_\\Sigma - R\_{pack})\\,i\_{pack} $ within a few $ \\tau\_1 $.
%%
%[text] ### 6.2 A step of the load
%[text] The current of the load flows first, then a larger one, as in a climb, then the first one again. Both are reduced if they would empty a small battery. Theory: equation (5), summed over the steps.
pulse = battery_load_step(p);
%[text] At each step the voltage of levels 1 and 2 jumps by $ R\_{pack}\\,\\Delta i\_{pack} $. In level 2 the slow part follows within a few $ \\tau\_1 $, down after the rise of the load and up again after its fall. What does not come back is the charge that was taken out. Level 0 shows none of this.
%%
%[text] ### 6.3 Power over the current
%[text] The load is kept until the slow part has settled. Theory: $ P = V\_0\\,i\_{pack} - R\_\\Sigma\\,i\_{pack}^2 $ at the state of charge of the start.
power_curve = battery_power(p);
%[text] The power has its maximum (9) where the voltage has fallen to one half. More current then gives less power. The dotted line is the load of the form.
%%
%[text] ### 6.4 The loop with the motors
%[text] The voltage starts one percent beside its balance, with all motors at full duty and constant speed. Theory: equation (12).
loop = battery_loop(p);
%[text] The error changes its sign with every step, and its size is multiplied by $ G $. It shrinks for $ G < 1 $ and would grow for $ G > 1 $; the program refuses to start with such a battery.
%%
%[text] ## 7. Range of validity
%[text] The temperature is left out: a cold battery has a much higher resistance and delivers less charge, and a loaded battery warms itself. Ageing is left out as well; it raises the resistance and lowers the capacity. The resistance of a real cell also grows near empty, where the voltage falls faster than calculated here. Before the results are used for a real flight, the resistances, the time constant and the voltage curve have to be measured: a load step as in 6.2 gives $ R\_{pack} $ from the jump and $ (N\_s/N\_p)\\,R\_1 $ and $ \\tau\_1 $ from the recovery.
%%
%[text] ## Appendix: where the equations are in the program
%[text:table]
%[text] | Equations | Block of the model | Function | Level |
%[text] | --- | --- | --- | --- |
%[text] | (1), (2), (4), (5) | `vehicle/physics/battery` | [batteryStep](matlab:open_project_file('src/+power/batteryStep.m')) | L0 idealSource, L1 rint, L2 thevenin |
%[text] | $ V\_{oc}(S) $ | the same | [openCircuitVoltage](matlab:open_project_file('src/+power/openCircuitVoltage.m')) | L1, L2 |
%[text] | sum of the currents | `vehicle/physics/battery_current_sum` | [batteryCurrentSum](matlab:open_project_file('src/+propulsion/batteryCurrentSum.m')) | all |
%[text] | (12) | checked once at the start | [checkFeedbackGain](matlab:open_project_file('src/+power/checkFeedbackGain.m')) | L1, L2 |
%[text:table]
%[text] The model starts with level 0. The level is set in the configuration of the battery; the [reference](matlab:open_project_file('docs/live/reference.m')) lists the levels of the named sets.

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"inline"}
%---
