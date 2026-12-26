%[text] # Electric motor with speed control
%[text] A rotor follows its speed command only as fast as its motor allows. This chapter derives, for any motor of this kind, the current it draws, the highest speed it reaches, how fast it follows a command and where this ends. Section 2 is a form: put in the numbers of a motor, run the page, and every result and plot below is computed for it.
%[text:tableOfContents]{"heading":"Contents"}
%%
%[text] ## 1. Conventions and assumptions
%[text] The speed $ \\omega \\ge 0 $ is the magnitude of the angular velocity. A current $ i > 0 $ drives the shaft, $ i < 0 $ brakes it. A dot marks the derivative with respect to time. All equations hold in SI units, angles in radians.
%[text:table]
%[text] | Symbol | Meaning | Unit |
%[text] | --- | --- | --- |
%[text] | $ \\omega $, $ \\omega\_{ref} $, $ \\omega\_0 $ | speed, commanded speed, operating speed | rad/s |
%[text] | $ V $, $ d $ | supply voltage, duty of the speed controller | V, 1 |
%[text] | $ i $, $ i\_0 $ | motor current, no-load current | A |
%[text] | $ R $, $ J $ | resistance of the winding, moment of inertia | Ω, kg m² |
%[text] | $ K $, $ K\_v $ | motor constant, speed constant | N m/A, rpm/V |
%[text] | $ Q\_m $, $ Q\_L $ | torque of the motor, torque of the load | N m |
%[text] | $ k\_Q $ | load torque divided by the square of the speed | N m s²/rad² |
%[text] | $ k\_p $, $ k\_i $ | gains of the speed controller | s/rad, 1/rad |
%[text] | $ \\tau $, $ \\tau\_0 $ | wanted time constant, time constant of the motor itself | s |
%[text:table]
%[text] The following is assumed:
%[text] 1. Motor and speed controller act together like a direct-current motor that sees the mean voltage $ d\\,V $, with a duty $ 0 \\le d \\le 1 $.
%[text] 2. The current settles at once: the time constant $ L/R $ of the winding is much shorter than that of the speed.
%[text] 3. The speed controller has no losses, and the resistance $ R $ is constant.
%[text] 4. Friction is a constant torque, expressed by the no-load current $ i\_0 $.
%[text] 5. The load torque grows with the square of the speed, as for a propeller in still air.
%[text] 6. The shaft is rigid, and its moment of inertia $ J $ contains everything that turns. \
%%
%[text] ## 2. Parameters: the form
%[text] Replace `[]` by a number to describe a motor. An empty field keeps the value of this project. The speed constant $ K\_v $ is usually given in revolutions per minute and volt. The operating speed $ \\omega\_0 $ is the speed around which the motor works, for a multicopter the speed in hover.
project = home_setup();
p = motor_data(project, ...
    Kv = [], ...        % rpm/V, speed constant
    R = [], ...         % ohm, resistance of the winding
    i0 = [], ...        % A, no-load current
    J = [], ...         % kg m^2, moment of inertia of everything that turns
    kQ = [], ...        % N m s^2/rad^2, load torque divided by the square of the speed
    V = [], ...         % V, supply voltage
    imax = [], ...      % A, largest driving current
    ibrake = [], ...    % A, largest braking current
    omega0 = [], ...    % rad/s, operating speed
    omegamax = [], ...  % rad/s, highest speed command
    tau = []);          % s, wanted time constant of the speed
motor_parameters(p)
%%
%[text] ## 3. Theory
%[text] Figure 1 shows the motor as an electric circuit on the left and as a turning shaft on the right. The source $ d\\,V $ is the voltage that the speed controller applies; the circle is the voltage that the turning motor induces itself.
motor_schematic()
%[text] **Figure 1.** Equivalent circuit of the motor and the torques on its shaft.
%%
%[text] ### 3.1 Voltage and torque
%[text] The induced voltage is proportional to the speed and opposes the applied one. The rest of the voltage drops across the winding:
%[text]{"align":"center"} $ d\\,V = R\\,i + K\\,\\omega \\qquad (1) $
%[text] Multiplied by $ i $, this is a balance of power. The part $ R\\,i^2 $ becomes heat, and the part $ K\\,\\omega\\,i $ must equal the mechanical power, torque times $ \\omega $. The same constant $ K $ therefore links current and torque. Friction takes away the share that belongs to $ i\_0 $:
%[text]{"align":"center"} $ Q\_m = K\\,(i - i\_0) \\qquad (2) $
%[text] Without load and losses (1) reads $ \\omega = V/K $ at full duty, which defines the speed constant. With $ K\_v $ in revolutions per minute and volt:
%[text]{"align":"center"} $ K = \\frac{60}{2\\pi\\,K\_v} \\qquad (3) $
%[text] The propeller loads the shaft with the torque
%[text]{"align":"center"} $ Q\_L = k\_Q\\,\\omega^2 \\qquad (4) $
%[text] ### 3.2 Equation of motion
%[text] Newton's second law for the rotation of the shaft gives
%[text]{"align":"center"} $ J\\,\\dot{\\omega} = K\\,(i - i\_0) - k\_Q\\,\\omega^2 \\qquad (5) $
%[text] With the current from (1), the speed depends only on the duty and on itself:
%[text]{"align":"center"} $ J\\,\\dot{\\omega} = \\frac{K}{R}\\,(d\\,V - K\\,\\omega) - K\\,i\_0 - k\_Q\\,\\omega^2 \\qquad (6) $
%[text] The term $ K^2 \\omega / R $ acts like a brake that the motor carries in itself: the faster it turns, the less current flows.
%[text] ### 3.3 Constant speed
%[text] At constant speed the left side of (5) is zero. The current follows from the load, and the duty from (1):
%[text]{"align":"center"} $ i\_s(\\omega) = \\frac{k\_Q\\,\\omega^2}{K} + i\_0 \\qquad (7) $
%[text]{"align":"center"} $ d\_s(\\omega) = \\frac{K\\,\\omega + R\\,i\_s(\\omega)}{V} \\qquad (8) $
%[text] The supply delivers the current $ d\\,i $, because the speed controller has no losses. The duty cannot exceed one. With $ d\_s = 1 $, (8) is a quadratic equation for the highest speed $ \\omega\_V $ at the voltage $ V $:
%[text]{"align":"center"} $ \\omega\_V = \\frac{-K + \\sqrt{K^2 + 4\\,c\\,(V - R\\,i\_0)}}{2\\,c}, \\qquad c = \\frac{R\\,k\_Q}{K} \\qquad (9) $
%[text] The speed controller also limits the current to $ i\_{max} $. By (7) this gives a second bound, $ \\omega\_I = \\sqrt{K\\,(i\_{max} - i\_0)/k\_Q} $. The highest speed is the smaller one, $ \\omega\_{top} = \\min(\\omega\_V,\\,\\omega\_I) $.
%[text] A command above $ \\omega\_{top} $ cannot be followed, whatever the speed controller does.
%[text] ### 3.4 Speed control
%[text] The speed controller applies the duty that the commanded speed $ \\omega\_{ref} $ needs according to (8). It corrects the remaining error $ e = \\omega\_{ref} - \\omega $ with a proportional and an integral part:
%[text]{"align":"center"} $ d = d\_s(\\omega\_{ref}) + k\_p\\,e + z, \\qquad \\dot{z} = k\_i\\,e \\qquad (10) $
%[text] Near the operating speed $ \\omega\_0 $ the square in (6) is replaced by its tangent. For a constant command this leaves a linear equation for the error:
%[text]{"align":"center"} $ \\dot{e} = -\\left( \\frac{1}{\\tau\_0} + \\frac{K V}{R J}\\,k\_p \\right) e - \\frac{K V}{R J}\\,z \\qquad (11) $
%[text] Here $ \\tau\_0 $ is the time constant that the motor has by itself, without the gains:
%[text]{"align":"center"} $ \\tau\_0 = \\frac{J}{K^2/R + 2\\,k\_Q\\,\\omega\_0} \\qquad (12) $
%[text] The gain $ k\_p $ is chosen so that the bracket in (11) becomes $ 1/\\tau $ with a wanted time constant $ \\tau $. The integral part acts five times more slowly:
%[text]{"align":"center"} $ k\_p = \\frac{R J}{K V} \\left( \\frac{1}{\\tau} - \\frac{1}{\\tau\_0} \\right), \\qquad k\_i = \\frac{k\_p}{5\\,\\tau} \\qquad (13) $
%[text] This makes sense only for $ \\tau < \\tau\_0 $. A motor that is faster by itself needs no gain, and both are set to zero.
%[text] ### 3.5 One response for all motors
%[text] With the gains (13), and time measured in units of $ \\tau $, all parameters of the motor drop out of (10) and (11) except the ratio $ \\tau/\\tau\_0 $. After a step $ \\Delta\\omega $ of the command, the error is
%[text]{"align":"center"} $ \\frac{e(t)}{\\Delta\\omega} = \\frac{(1 + s\_2)\\,e^{s\_1 t/\\tau} - (1 + s\_1)\\,e^{s\_2 t/\\tau}}{s\_2 - s\_1}, \\qquad s\_{1,2} = -\\frac{1}{2} \\left( 1 \\pm \\sqrt{1 - \\frac{4}{5} \\left( 1 - \\frac{\\tau}{\\tau\_0} \\right)} \\right) \\qquad (14) $
%[text] The root is always real, so the speed never oscillates, for no motor. It passes the command once, because the integral part has to empty again, and then returns. The overshoot is largest for a slow motor that is made fast ( $ \\tau/\\tau\_0 \\to 0 $ ), where it reaches about twelve percent of the step, and vanishes for $ \\tau = \\tau\_0 $. Without gains the error is $ e^{-t/\\tau\_0} $.
motor_universal(p)
%[text] **Figure 2.** Left: response (14) for three ratios of the time constants and for the motor of the form. Right: overshoot over the ratio; the circle marks the motor of the form.
%%
%[text] ### 3.6 Limits of current and voltage
%[text] The current is limited to $ i\_{max} $ when driving and to $ i\_{brake} $ when braking, and at full duty the voltage leaves at most $ (V - K \\omega\_0)/R $. By (5) and (7) the shaft then accelerates at the operating speed with at most
%[text]{"align":"center"} $ \\alpha\_{max} = \\frac{K\\,\\left( \\min\\left( i\_{max},\\,(V - K \\omega\_0)/R \\right) - i\_s(\\omega\_0) \\right)}{J} \\qquad (15) $
%[text] The linear response (14) begins with the slope $ \\Delta\\omega/\\tau $. It is possible only while this slope stays below $ \\alpha\_{max} $. This gives the largest step that is still followed linearly:
%[text]{"align":"center"} $ \\Delta\\omega\_{lin} = \\alpha\_{max}\\,\\min(\\tau,\\,\\tau\_0) \\qquad (16) $
%[text] Beyond it the time for a step grows with its size. A shorter $ \\tau $ makes small steps faster but shrinks the range in which it holds.
%[text] ### 3.7 The simple lag
%[text] When voltage and current do not matter, the motor is often described by one first-order lag:
%[text]{"align":"center"} $ \\tau\\,\\dot{\\omega} = \\omega\_{ref} - \\omega \\qquad (17) $
%[text] Compared with (14) it lacks the overshoot, and it knows neither $ \\omega\_{top} $ nor $ \\alpha\_{max} $. It is a good description for steps below $ \\Delta\\omega\_{lin} $ and commands below $ \\omega\_{top} $.
%%
%[text] ## 4. Results for the motor of the form
motor_character(p)
%[text] Two checks show whether the parameters fit together. The highest speed command $ \\omega\_{max} $ should lie below $ \\omega\_{top} $; otherwise the motor cannot follow the largest commands. The ratio $ \\tau/\\tau\_0 $ should lie below one; otherwise the wanted time constant has no effect.
%%
%[text] ## 5. Experiments
%[text] The simulation solves (1), (5) and (10) step by step with all limits. The theory curves come from the solutions (7), (8), (14) and (15). An agreement therefore shows that the solutions and the simulation are correct for these equations. It does not show that the assumptions of section 1 hold for a real motor; only a measurement can.
%[text] ### 5.1 Constant speed
%[text] The motor settles at nine speeds, up to the highest one that it can be commanded to and can reach. The red lines are the limits of duty and current.
steady = motor_steady_state(p);
%[text] The current grows with the square of the speed, starting from $ i\_0 $. The duty has a part proportional to the speed, from the induced voltage, and a curved part from the voltage across the winding. The first curve that meets its red line sets $ \\omega\_{top} $.
%%
%[text] ### 5.2 A step inside the linear range
%[text] The step is smaller than $ \\Delta\\omega\_{lin} $.
small = motor_small_step(p);
%[text] The simulation follows (14). For $ \\tau < \\tau\_0 $ it starts like the simple lag and then shows the overshoot of figure 2.
%%
%[text] ### 5.3 A step beyond the linear range
%[text] The step is four times $ \\Delta\\omega\_{lin} $, or smaller if the motor cannot reach that speed, and is then taken back.
large = motor_large_step(p);
%[text] While the current or the duty is at its limit, the speed rises along the red line at best and falls behind the simple lag.
%%
%[text] ## 6. Range of validity
%[text] Three effects are left out: losses in the speed controller, losses in the iron that grow with the speed, and the higher resistance of a warm winding. All three act in the same direction. A real motor draws more current from the supply and reaches a lower speed than calculated, most of all near full duty. The time response depends directly on $ J $ by (12) and (15), so an error of the moment of inertia appears in full in the largest acceleration.
%%
%[text] ## Appendix: where the equations are in the program
%[text:table]
%[text] | Equations | Block of the model | Function | Level |
%[text] | --- | --- | --- | --- |
%[text] | (1) | `vehicle/physics/rotor_group/motor_electrical` | [dcMotorCurrent](../../src/+propulsion/dcMotorCurrent.m) | L1 |
%[text] | (2), (4) to (6) | `vehicle/physics/rotor_group/motor_mechanical` | [dcMotorSpeedStep](../../src/+propulsion/dcMotorSpeedStep.m) | L1 |
%[text] | (7), (8), (10), limits | `vehicle/physics/rotor_group/esc` | [escGovernorStep](../../src/+propulsion/escGovernorStep.m) | L1 |
%[text] | (3), (13) | computed once | [escMotorCalibration](../../src/+propulsion/escMotorCalibration.m) | L1 |
%[text] | (17) | `vehicle/physics/rotor_group/motor_mechanical` | [motorMechanicalStep](../../src/+propulsion/motorMechanicalStep.m) | L0 |
%[text:table]
%[text] In the program, the simple lag has a second, longer time constant for a falling speed.

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"inline"}
%---
