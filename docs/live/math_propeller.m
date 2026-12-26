%[text] # Propeller
%[text] The propeller turns the torque of the motor into thrust. This chapter derives thrust and torque from the momentum of the air and from the lift of the blades, and then adds what changes them: climb, forward flight and the ground. The last part collects the forces and moments that a rotor passes to the body.
%[text:tableOfContents]{"heading":"Contents"}
p = home_setup();
%%
%[text] ## 1. Conventions
%[text] The unit vector $ \\hat{a} $ points along the thrust axis, upwards in hover. $ V\_c > 0 $ is a climb, that is a motion along $ \\hat{a} $ through the air. The sense of rotation is $ s = 1 $ for counter-clockwise and $ s = -1 $ for clockwise, seen from above. Speeds are often divided by the speed of the blade tip $ \\omega R $; the results are the ratios $ \\mu $, $ \\lambda $ and $ \\lambda\_c $.
%[text:table]
%[text] | Symbol | Meaning | Unit |
%[text] | --- | --- | --- |
%[text] | $ T $, $ Q $ | thrust and torque of one rotor | N, N m |
%[text] | $ \\omega $, $ R $ | rotor speed, radius of the propeller | rad/s, m |
%[text] | $ \\rho $, $ \\rho\_0 $ | air density, reference density | kg/m³ |
%[text] | $ A = \\pi R^2 $ | disk area | m² |
%[text] | $ v\_i $ | speed that the rotor adds to the air (induced velocity) | m/s |
%[text] | $ \\lambda = (V\_c + v\_i)/(\\omega R) $, $ \\lambda\_c = V\_c/(\\omega R) $ | inflow ratio, climb ratio | 1 |
%[text] | $ \\mu = \|v\_\\perp\|/(\\omega R) $ | ratio of the speed in the rotor plane | 1 |
%[text] | $ \\sigma $, $ \\theta $ | blade area over disk area, blade pitch at three quarters of the radius | 1, rad |
%[text] | $ a $, $ C\_{d0} $ | lift slope and drag coefficient of the blade | 1/rad, 1 |
%[text] | $ \\kappa $ | factor for the losses of a real, uneven inflow | 1 |
%[text:table]
%%
%[text] ## 2. Assumptions
%[text] 1. The air is incompressible, and the flow is steady at every moment.
%[text] 2. The induced velocity is the same over the whole disk; the factor $ \\kappa $ corrects the power for this.
%[text] 3. The blades are rigid, and their lift grows linearly with the angle of attack. There is no stall.
%[text] 4. The rotors do not disturb one another, and the body does not disturb the rotors. \
%[text] Radius and hover coefficients belong to the simulated propeller; the blade data are typical values and not measured:
propeller_parameters(p)
%%
%[text] %[text:anchor:propeller] ## 3. Theory
%[text] ### 3.1 Momentum of the air
%[text] The rotor pushes air downwards. The mass flow through the disk is $ \\rho A (V\_c + v\_i) $, and far below the rotor the air has gained twice the induced velocity. Thrust is mass flow times gained speed:
%[text]{"align":"center"} $ T = 2\\,\\rho A\\,(V\_c + v\_i)\\,v\_i \\qquad (1) $
%[text] In hover, with $ V\_c = 0 $, the induced velocity follows directly:
%[text]{"align":"center"} $ v\_h = \\sqrt{\\frac{T}{2\\,\\rho A}} \\qquad (2) $
%[text] With the thrust coefficient $ C\_T = T / (\\rho A\\,(\\omega R)^2) $, and with Glauert's extension to a motion in the rotor plane, (1) becomes
%[text]{"align":"center"} $ C\_T = 2\\,(\\lambda - \\lambda\_c)\\,\\sqrt{\\mu^2 + \\lambda^2} \\qquad (3) $
%[text] ### 3.2 Lift of the blades
%[text] A blade element at the radius $ r $ moves with the speed $ \\omega r $. The inflow comes from above and reduces its angle of attack from $ \\theta $ to $ \\theta - \\lambda R / r $. The lift of all elements, added from the hub to the tip and averaged over one turn, gives a second expression for the thrust:
%[text]{"align":"center"} $ C\_T = \\frac{\\sigma a}{2} \\left( \\frac{\\theta}{3} \\left( 1 + \\frac{3}{2}\\,\\mu^2 \\right) - \\frac{\\lambda}{2} \\right) \\qquad (4) $
%[text] Equations (3) and (4) together determine the two unknowns $ C\_T $ and $ \\lambda $. For a vertical climb ( $ \\mu = 0 $ ) they lead to a quadratic equation with the solution
%[text]{"align":"center"} $ \\lambda = -\\frac{1}{2}\\left( \\frac{\\sigma a}{8} - \\lambda\_c \\right) + \\sqrt{ \\frac{1}{4}\\left( \\frac{\\sigma a}{8} - \\lambda\_c \\right)^2 + \\frac{\\sigma a\\,\\theta}{12} } \\qquad (5) $
%[text] In forward flight the simulation solves (3) and (4) numerically with Newton's method.
%[text] ### 3.3 Torque
%[text] The power $ Q\\,\\omega $ lifts the vehicle, accelerates the air and overcomes the drag of the blades. The three terms appear in this order, divided by $ \\rho A\\,(\\omega R)^3 $:
%[text]{"align":"center"} $ C\_Q = \\lambda\_c\\,C\_T + \\kappa\\,(\\lambda - \\lambda\_c)\\,C\_T + \\frac{\\sigma\\,C\_{d0}}{8}\\,(1 + 4.65\\,\\mu^2), \\qquad Q = \\rho A\\,\\omega^2 R^3\\,C\_Q \\qquad (6) $
%[text] ### 3.4 Hover: the square law
%[text] In hover $ \\lambda $ and with it both coefficients are constant, so thrust and torque grow with the square of the speed:
%[text]{"align":"center"} $ T = k\_F\\,\\omega^2, \\qquad Q = k\_Q\\,\\omega^2 \\qquad (7) $
%[text] Here $ k\_F = C\_T\\,\\rho\_0 \\pi R^4 $ and $ k\_Q = C\_Q\\,\\rho\_0 \\pi R^5 $. The two constants are known for the simulated propeller. The pitch $ \\theta $ and the drag $ C\_{d0} $ are not, so they are computed backwards from (2), (4) and (6). Hence all descriptions agree in hover at the density $ \\rho\_0 $.
%[text] ### 3.5 Tables of the maker
%[text] Makers of propellers publish measured coefficients over the advance ratio $ J $, the way per turn in units of the diameter $ D $. With $ n = \\omega / 2\\pi $ turns per second:
%[text]{"align":"center"} $ J = \\frac{V\_c}{n D}, \\qquad T = C\_T^{\*}(J)\\,\\rho\\,n^2 D^4, \\qquad Q = \\frac{C\_P^{\*}(J)}{2\\pi}\\,\\rho\\,n^2 D^5 \\qquad (8) $
%[text] The star marks that these coefficients are scaled with $ n D $ and not with $ \\omega R $. Until measured tables are available, the table is computed from (3) to (6).
%[text] ### 3.6 Forward flight
%[text] In forward flight the advancing blade meets the air faster than the retreating one. The rotor then feels a drag $ \\vec{H} $ against the motion and a rolling moment $ \\vec{M}\_r $, both proportional to the air velocity $ \\vec{v}\_\\perp $ in the rotor plane:
%[text]{"align":"center"} $ \\vec{H} = -\\lambda\_1\\,\\omega\\,\\vec{v}\_\\perp, \\qquad \\vec{M}\_r = -s\\,\\mu\_1\\,\\omega\\,\\vec{v}\_\\perp \\qquad (9) $
%[text] The rolling moments of rotors with opposite rotation cancel; the drag forces add. The level gzFull, which copies the Gazebo simulator, leaves out the sign $ s $.
%[text] ### 3.7 Near the ground
%[text] The ground slows the downwash, and the same rotor speed gives more thrust. Cheeseman and Bennett replaced the ground by a mirrored rotor below it. For a hub at the height $ z $ they found
%[text]{"align":"center"} $ \\frac{T}{T\_\\infty} = \\frac{1}{1 - (R/4z)^2} \\qquad (10) $
%[text] The formula fails very close to the ground, so $ z $ is not taken below half a radius. Between four and eight radii the gain, which is then below half a percent, is faded out to zero.
%[text] ### 3.8 Descent
%[text] A rotor that descends about as fast as its own downwash sinks into a ring vortex. Momentum theory has no solution there. The simulation computes no force for this state, but it marks the result as invalid in the range
%[text]{"align":"center"} $ -2\\,v\_h \< V\_c \< -\\frac{v\_h}{2} \\qquad (11) $
%[text] ### 3.9 Force and moment on the body
%[text] The body feels the thrust, the drag and, against the rotation, the torque of the propeller. A rotor is also a gyroscope with the angular momentum $ s J \\omega\\,\\hat{a} $. When its speed changes or the body turns with $ \\vec{\\Omega} $, the change of this momentum acts on the body:
%[text]{"align":"center"} $ \\vec{F} = T\\,\\hat{a} + \\vec{H} + \\vec{F}\_u \\qquad (12) $
%[text]{"align":"center"} $ \\vec{M} = -s\\,Q\\,\\hat{a} + \\vec{M}\_r - s\\,J \\left( \\dot{\\omega}\\,\\hat{a} + \\omega\\,\\vec{\\Omega} \\times \\hat{a} \\right) \\qquad (13) $
%[text] The force $ \\vec{F}\_u $ comes from a propeller mass $ m\_p $ whose centre lies the distance $ e $ off the axis. It has the magnitude $ m\_p\\,e\\,\\omega^2 $, turns with the rotor and makes the vehicle vibrate.
%%
%[text] ## 4. Experiments
%[text] The theory curves use the equations above and the values of section 2. The circles are results of the simulation model. An agreement shows that the program solves the equations correctly; none of the experiments is a measurement.
%[text] ### 4.1 Hover
%[text] Thrust and torque over the rotor speed: equation (7) and the blade theory of the model.
hovering = propeller_hover(p, linspace(0.15, 1, 9) * p.propulsion.SIM_GZ_EC_MAX);
%[text] The square law and the blade theory give the same values, because pitch and drag were computed from hover. Four times the thrust needs twice the speed. The dotted line is the thrust that carries a quarter of the weight, so it meets the curve at the hover speed.
%%
%[text] ### 4.2 Vertical climb
%[text] The rotor keeps its hover speed while the vehicle climbs, at most 1.4 times as fast as the induced velocity in hover. The curve is equation (5) put into (4); the model finds the inflow with Newton's method.
climbing = propeller_climb(p);
%[text] The thrust falls as the climb gets faster, because the inflow reduces the angle of attack of the blades. This damps vertical motion. The square law does not contain the effect.
%%
%[text] ### 4.3 Ground effect
%[text] The thrust factor over the height of the hub, in radii: equation (10) and the model.
ground = propeller_ground_effect(p, [0.5 0.6 0.75 1 1.5 2 3 4 5 6 7 8 9]);
%[text] The gain is large only below about one radius. A vehicle that hovers at a constant rotor speed therefore floats just before it touches the ground.
%%
%[text] ## 5. Range of validity
%[text] The theory holds for hover, climb, slow descent and moderate forward flight. Thrust and torque in hover come from the given coefficients; how thrust falls in a climb follows from assumed blade data and has not been measured. For another propeller, the coefficients, the radius and the blade data have to be replaced together. The theory does not cover the ring vortex, the influence of one rotor on another, or the bending of the blades. Level gzHover uses (7) only; gzFull adds (9); bemt uses (3) to (6) and (9); advanceRatioTable uses (8) and (9). The effects of the ground, the imbalance and the warning (11) have their own switches.
%%
%[text] ## Appendix: where the equations are in the program
%[text:table]
%[text] | Equations | Block of the model | Function |
%[text] | --- | --- | --- |
%[text] | (3) to (9) | `vehicle/physics/rotor_group/propeller_aero` | [propellerStep](../../src/+propulsion/propellerStep.m), [bemtInflow](../../src/+propulsion/bemtInflow.m), [bemtCoefficients](../../src/+propulsion/bemtCoefficients.m) |
%[text] | (8) | the same | [propellerThrustTorque](../../src/+propulsion/propellerThrustTorque.m) |
%[text] | pitch and drag from hover | computed once | [bemtCalibration](../../src/+propulsion/bemtCalibration.m) |
%[text] | (10) | `vehicle/physics/rotor_group/ground_effect` | [groundEffectFactor](../../src/+propulsion/groundEffectFactor.m) |
%[text] | (2), (11) | `vehicle/physics/rotor_group/vortex_ring` | [inVortexRing](../../src/+propulsion/inVortexRing.m) |
%[text] | force of the imbalance | `vehicle/physics/rotor_group/imbalance` | [imbalanceForce](../../src/+propulsion/imbalanceForce.m) |
%[text] | (12), (13) | `vehicle/physics/rotor_group/hub_wrench` | [hubWrench](../../src/+propulsion/hubWrench.m) |
%[text:table]

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"inline"}
%---
