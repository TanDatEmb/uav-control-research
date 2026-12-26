%[text] # Electric motor and speed control of a rotor
%[text] A multicopter steers by changing the speed of its rotors, so the flight controller can never be faster than the motors. This chapter derives how fast a rotor follows its speed command, what current it draws and where its limits are. The result is compared with the model in three experiments.
%[text:tableOfContents]{"heading":"Contents"}
p = home_setup();
%%
%[text] ## 1. Conventions
%[text] The rotor speed $ \\omega $ is the magnitude of the angular velocity and is never negative; the direction of rotation enters only where the rotor acts on the body. A motor current $ i > 0 $ drives the rotor, $ i < 0 $ brakes it. All quantities are in SI units, angles in radians.
%[text:table]
%[text] | Symbol | Meaning | Unit |
%[text] | --- | --- | --- |
%[text] | $ \\omega $, $ \\omega\_{ref} $ | rotor speed and its command | rad/s |
%[text] | $ i $, $ i\_0 $ | motor current, no-load current | A |
%[text] | $ V $, $ d $ | bus voltage, duty of the speed controller between 0 and 1 | V, 1 |
%[text] | $ R $ | resistance of the winding | Ω |
%[text] | $ K $ | motor constant | N m/A = V s/rad |
%[text] | $ J $ | moment of inertia of motor bell and propeller | kg m² |
%[text] | $ k\_Q $ | torque coefficient of the propeller | N m s²/rad² |
%[text] | $ \\tau $ | time constant of the speed | s |
%[text:table]
%%
%[text] ## 2. Assumptions
%[text] 1. The three-phase motor and its electronic speed controller act together like one direct-current motor that sees the mean voltage $ d\\,V $.
%[text] 2. The current settles at once. The inductance of the winding is left out, because its time constant is much shorter than that of the rotor.
%[text] 3. The speed controller has no losses, and the winding keeps its temperature, so $ R $ is constant.
%[text] 4. Friction is a constant torque, expressed by the no-load current $ i\_0 $.
%[text] 5. The propeller torque grows with the square of the speed. This holds in hover and slow flight; the chapter on the propeller treats the other cases. \
%[text] The numerical values are typical for a motor of this size and have not been measured on the real one:
motor_parameters(p)
%%
%[text] ## 3. Theory
%[text] Figure 1 shows the motor as an electric circuit on the left and as a turning shaft on the right. The voltage source $ d\\,V $ is what the speed controller applies; the circle is the voltage that the turning motor induces itself.
motor_schematic()
%[text] **Figure 1.** Equivalent circuit of the motor and the torques on its shaft.
%[text] ### 3.1 Voltage and torque
%[text] The turning motor induces a voltage proportional to its speed, which opposes the applied one. The rest of the voltage drops across the winding:
%[text]{"align":"center"} $ d\\,V = R\\,i + K\\,\\omega \\qquad (1) $
%[text] The electrical power that is not turned into heat is $ K\\,\\omega\\,i $. It must equal the mechanical power, torque times $ \\omega $. The same constant $ K $ therefore links current and torque, and friction takes away the part that belongs to $ i\_0 $:
%[text]{"align":"center"} $ Q\_{motor} = K\\,(i - i\_0) \\qquad (2) $
%[text] The propeller loads the shaft with the torque
%[text]{"align":"center"} $ Q\_{prop} = k\_Q\\,\\omega^2 \\qquad (3) $
%[text] ### 3.2 Equation of motion
%[text] Newton's second law for the rotation of the shaft gives
%[text]{"align":"center"} $ J\\,\\dot{\\omega} = K\\,(i - i\_0) - k\_Q\\,\\omega^2 \\qquad (4) $
%[text] With the current from (1), the speed depends only on the duty and on itself:
%[text]{"align":"center"} $ J\\,\\dot{\\omega} = \\frac{K}{R}\\,(d\\,V - K\\,\\omega) - K\\,i\_0 - k\_Q\\,\\omega^2 \\qquad (5) $
%[text] The term $ K^2 \\omega / R $ acts like a brake that the motor carries in itself: the faster it turns, the less current flows.
%[text] ### 3.3 Constant speed
%[text] At constant speed the left side of (4) is zero. The current follows from the load, and the duty from (1):
%[text]{"align":"center"} $ i\_s(\\omega) = \\frac{k\_Q\\,\\omega^2}{K} + i\_0 \\qquad (6) $
%[text]{"align":"center"} $ d\_s(\\omega) = \\frac{K\\,\\omega + R\\,i\_s(\\omega)}{V} \\qquad (7) $
%[text] The battery supplies the current $ d\\,i $, because without losses in the speed controller the power on both sides is the same.
%[text] The duty cannot exceed one. Putting $ d\_s = 1 $ into (7) gives the highest speed that the motor reaches at the voltage $ V $:
%[text]{"align":"center"} $ \\omega\_{top} = \\frac{-K + \\sqrt{K^2 + 4\\,c\\,(V - R\\,i\_0)}}{2\\,c}, \\qquad c = \\frac{R\\,k\_Q}{K} \\qquad (8) $
%[text] A command above $ \\omega\_{top} $ cannot be followed, whatever the speed controller does.
%[text] ### 3.4 Speed control
%[text] The speed controller applies the duty that the commanded speed needs according to (7), and corrects the remaining error $ e = \\omega\_{ref} - \\omega $ with a proportional and an integral part:
%[text]{"align":"center"} $ d = d\_s(\\omega\_{ref}) + k\_p\\,e + z, \\qquad \\dot{z} = k\_i\\,e \\qquad (9) $
%[text] For small errors around the hover speed $ \\omega\_h $, the square in (5) is replaced by its tangent. With a constant command this leaves two linear equations:
%[text]{"align":"center"} $ J\\,\\dot{e} = -\\left( \\frac{K^2}{R} + 2\\,k\_Q\\,\\omega\_h + \\frac{K V}{R}\\,k\_p \\right) e - \\frac{K V}{R}\\,z \\qquad (10) $
%[text]{"align":"center"} $ \\dot{z} = k\_i\\,e \\qquad (11) $
%[text] The bracket in (10) sets the speed of the response. Without control ( $ k\_p = 0 $ ) the motor has its own time constant
%[text]{"align":"center"} $ \\tau\_0 = J \\left( \\frac{K^2}{R} + 2\\,k\_Q\\,\\omega\_h \\right)^{-1} $
%[text] The gain $ k\_p $ makes the error decay with a wanted time constant $ \\tau < \\tau\_0 $. The integral part is made five times slower, so that it removes a lasting error without disturbing the fast motion:
%[text]{"align":"center"} $ k\_p = \\max\\left( 0,\\; \\frac{R\\,J}{K V} \\left( \\frac{1}{\\tau} - \\frac{1}{\\tau\_0} \\right) \\right), \\qquad k\_i = \\frac{k\_p}{5\\,\\tau} \\qquad (12) $
%[text] For a motor that is by itself faster than wanted ( $ \\tau\_0 \\le \\tau $ ) both gains are zero. The speed then follows from the duty (7) alone, and nothing corrects a wrong voltage or an unexpected load.
%[text] ### 3.5 Current limit
%[text] The electronics limit the current to $ i\_{max} $ when driving and to $ i\_{brake} $ when braking. For a large step the current stays at its limit, and by (4) the rotor cannot accelerate faster than
%[text]{"align":"center"} $ \\dot{\\omega}\_{max} = \\frac{K\\,(i\_{max} - i\_0) - k\_Q\\,\\omega^2}{J} \\qquad (13) $
%[text] The time for a large step then grows with its size, unlike in a linear system. The limit acts when the speed controller asks for more current than this; whether a given step does so depends on the motor.
%[text] ### 3.6 The simple description
%[text] Many flight simulators leave out voltage and current and describe the rotor by one first-order lag:
%[text]{"align":"center"} $ \\tau\\,\\dot{\\omega} = \\omega\_{ref} - \\omega \\qquad (14) $
%[text] The time constant is shorter when the rotor speeds up than when it slows down. The model offers both descriptions: (14) is the level gzLag (L0), equations (1) to (13) are the level dcMotor (L1).
%[text] The time constant $ \\tau $ is an input of both descriptions. It is not derived from the motor, so it must be chosen anew for another one.
%[text] ### 3.7 What follows for this motor
%[text] The equations above turn the values of section 2 into the quantities that matter in flight:
motor_character(p)
%[text] Two comparisons show whether the parameters fit together. The highest speed command should not exceed the highest speed at this voltage, and the wanted time constant should be shorter than the motor's own.
%%
%[text] ## 4. Experiments
%[text] In each experiment one rotor of the simulation model turns in still air. The theory curves are computed from the equations above. An agreement shows that the program solves these equations correctly; it does not show that a real motor behaves like this.
%[text] ### 4.1 Current and duty at constant speed
%[text] The rotor starts at the hover speed and settles at several others, up to the highest speed it can be commanded to and can reach. The lines are equations (6) and (7), the circles the values of the model.
steady = motor_steady_state(p);
%[text] The current consists of the no-load current and a part that grows with the square of the speed, as the propeller load does. The duty has a part proportional to the speed, from the induced voltage, and a curved part from the voltage across the winding. The smaller the resistance, the straighter the line.
%%
%[text] ### 4.2 A small step
%[text] The command rises by one percent of the hover speed. The theory curve is the solution of (10) and (11).
small = motor_small_step(p, 0.01);
%[text] The model follows the linear theory. If $ k\_p > 0 $, the speed first rises like the simple lag, which is what (12) asks for; it then passes the command slightly and returns, because the integral part has to empty again. If $ k\_p = 0 $, the motor approaches the command with its own time constant and without overshoot.
%%
%[text] ### 4.3 A large step
%[text] The command rises by a quarter of the hover speed, or by less if the motor cannot reach that, and returns. The dashed red line in the upper plot is the largest acceleration (13); the red lines in the lower plot are the current limits.
large = motor_large_step(p);
%[text] While the current is at its limit, the speed cannot rise faster than the red line. The simple lag knows no such limit and is too fast there. Where the current stays below the limit, the two descriptions agree.
%%
%[text] ### 4.4 Another motor
%[text] The same equations hold for other motors. This example is a large motor with a propeller of 15 inches for a vehicle of four kilograms; its values are rounded estimates. Change them and run the section again. Only this section uses them; the project keeps its own values.
other = motor_variant(p, speedConstant=400, resistance=0.067, noLoadCurrent=1.3, currentLimit=30, inertia=2.5e-4, ...
    voltage=22.2, mass=4, thrustCoefficient=3.2e-5, torquePerThrust=0.019, commandLimit=700);
motor_character(p, other)
motor_large_step(other);
%[text] Motor 1 is the motor of the project, motor 2 the example. A heavy propeller turns more slowly and is harder to accelerate, so a large multicopter reacts more slowly to a disturbance.
%%
%[text] ### 4.5 A measured motor
%[text] The squares are the bench test of a real motor of the same size, the [T-Motor AIR2216II KV920](https://store.tmotor.com/goods.php?id=1220) with a propeller of ten inches. The line uses the resistance and the no-load current of its data sheet; only the torque of the propeller is fitted to the measurement.
measured = motor_measured(p);
%[text] The shape is right, but the calculated current is ten to twenty percent too low, and at full duty the calculated speed is about a fifth too high. Part of the power is lost where the equations contain no loss.
%%
%[text] ## 5. Range of validity
%[text] Sections 4.1 to 4.4 compare the program with the theory; only 4.5 compares the theory with a measurement, and only at constant speed. Three effects are missing that explain the difference: losses in the electronics, losses in the iron that grow with the speed, and the higher resistance of a warm winding. The calculated battery current is therefore too low and the highest speed too high.
%[text] The response to a step has not been compared with a measurement. It depends on the moment of inertia, which comes from the Gazebo model. There it fits a propeller of half the real length; a uniform bar of the full length would have about four times the value, and a real blade, which is thinner at the tip, lies between the two. The real rotor is therefore probably slower. Before a result depends on these quantities, they have to be measured on the motor in question.
%%
%[text] ## Appendix: where the equations are in the program
%[text:table]
%[text] | Equations | Block of the model | Function |
%[text] | --- | --- | --- |
%[text] | (1) | `vehicle/physics/rotor_group/motor_electrical` | [dcMotorCurrent](../../src/+propulsion/dcMotorCurrent.m) |
%[text] | (2) to (5) | `vehicle/physics/rotor_group/motor_mechanical` | [dcMotorSpeedStep](../../src/+propulsion/dcMotorSpeedStep.m) |
%[text] | (6), (7), (9), limits of the current | `vehicle/physics/rotor_group/esc` | [escGovernorStep](../../src/+propulsion/escGovernorStep.m) |
%[text] | (12) | computed once | [escMotorCalibration](../../src/+propulsion/escMotorCalibration.m) |
%[text] | (14) | `vehicle/physics/rotor_group/motor_mechanical` | [motorMechanicalStep](../../src/+propulsion/motorMechanicalStep.m) |
%[text:table]

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"inline"}
%---
