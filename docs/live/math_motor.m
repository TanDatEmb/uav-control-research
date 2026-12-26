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
%[text] ### 3.4 Speed control
%[text] The speed controller applies the duty that the commanded speed needs according to (7), and corrects the remaining error $ e = \\omega\_{ref} - \\omega $ with a proportional and an integral part:
%[text]{"align":"center"} $ d = d\_s(\\omega\_{ref}) + k\_p\\,e + z, \\qquad \\dot{z} = k\_i\\,e \\qquad (8) $
%[text] For small errors around the hover speed $ \\omega\_h $, the square in (5) is replaced by its tangent. With a constant command this leaves two linear equations:
%[text]{"align":"center"} $ J\\,\\dot{e} = -\\left( \\frac{K^2}{R} + 2\\,k\_Q\\,\\omega\_h + \\frac{K V}{R}\\,k\_p \\right) e - \\frac{K V}{R}\\,z \\qquad (9) $
%[text]{"align":"center"} $ \\dot{z} = k\_i\\,e \\qquad (10) $
%[text] The bracket in (9) sets the speed of the response. The gain $ k\_p $ is chosen so that the error decays with the wanted time constant $ \\tau $. The integral part is made five times slower, so that it removes a lasting error without disturbing the fast motion:
%[text]{"align":"center"} $ k\_p = \\frac{R}{K V} \\left( \\frac{J}{\\tau} - \\frac{K^2}{R} - 2\\,k\_Q\\,\\omega\_h \\right), \\qquad k\_i = \\frac{k\_p}{5\\,\\tau} \\qquad (11) $
%[text] ### 3.5 Current limit
%[text] The electronics limit the current to $ i\_{max} $ when driving and to $ i\_{brake} $ when braking. For a large step the current stays at its limit, and by (4) the rotor cannot accelerate faster than
%[text]{"align":"center"} $ \\dot{\\omega}\_{max} = \\frac{K\\,(i\_{max} - i\_0) - k\_Q\\,\\omega^2}{J} \\qquad (12) $
%[text] The time for a large step then grows with its size, unlike in a linear system.
%[text] ### 3.6 The simple description
%[text] Many flight simulators leave out voltage and current and describe the rotor by one first-order lag:
%[text]{"align":"center"} $ \\tau\\,\\dot{\\omega} = \\omega\_{ref} - \\omega \\qquad (13) $
%[text] The time constant is shorter when the rotor speeds up than when it slows down. The model offers both descriptions: (13) is the level gzLag (L0), equations (1) to (12) are the level dcMotor (L1).
%%
%[text] ## 4. Experiments
%[text] In each experiment one rotor of the simulation model turns in still air. The theory curves come from the equations above, not from the model, so an agreement checks both.
%[text] ### 4.1 Current and duty at constant speed
%[text] The rotor starts at the hover speed and settles at several others. The lines are equations (6) and (7), the circles the values of the model.
steady = motor_steady_state(p, linspace(0.2, 1, 9) * p.propulsion.SIM_GZ_EC_MAX);
%[text] The circles lie on the lines. The current grows with the square of the speed, as the propeller load does. The duty is almost a straight line, because the induced voltage $ K\\,\\omega $ is much larger than the voltage across the winding.
%%
%[text] ### 4.2 A small step
%[text] The command rises by one percent of the hover speed. The line is the solution of (9) and (10).
small = motor_small_step(p, 0.01);
%[text] The model follows the linear theory. It rises as fast as the simple lag at first, which is what (11) asks for. It then passes the command slightly and returns, an effect of the integral part that the simple lag does not have.
%%
%[text] ### 4.3 A large step
%[text] The command rises by a quarter of the hover speed and returns. The red line in the upper plot is the largest acceleration (12), the red lines in the lower plot are the current limits.
large = motor_large_step(p, 1/4);
%[text] The current reaches its limit at once and the speed starts along the red line, more slowly than the simple lag. This is the main difference between the two descriptions: they agree for small commands, but only the motor equations show how the current limits a large one.
%%
%[text] ## 5. Range of validity
%[text] The equations do not contain the inductance, the heating of the winding or the losses of the electronics, so they underestimate the current drawn from a real battery. Values measured on the real motor will replace the typical ones in section 2.
%%
%[text] ## Appendix: where the equations are in the program
%[text:table]
%[text] | Equations | Block of the model | Function |
%[text] | --- | --- | --- |
%[text] | (1) | `vehicle/physics/rotor_group/motor_electrical` | [dcMotorCurrent](../../src/+propulsion/dcMotorCurrent.m) |
%[text] | (2) to (5) | `vehicle/physics/rotor_group/motor_mechanical` | [dcMotorSpeedStep](../../src/+propulsion/dcMotorSpeedStep.m) |
%[text] | (6) to (8), limits of the current | `vehicle/physics/rotor_group/esc` | [escGovernorStep](../../src/+propulsion/escGovernorStep.m) |
%[text] | (11) | computed once | [escMotorCalibration](../../src/+propulsion/escMotorCalibration.m) |
%[text] | (13) | `vehicle/physics/rotor_group/motor_mechanical` | [motorMechanicalStep](../../src/+propulsion/motorMechanicalStep.m) |
%[text:table]

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"inline"}
%---
