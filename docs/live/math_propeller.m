%[text] # Propeller
%[text] The propeller turns the torque of the motor into thrust. This chapter derives thrust and torque from the momentum of the air and from the lift of the blades, and then adds what changes them: climb, forward flight and the ground. The last part collects the forces and moments that a rotor passes to the body. Section 3 is a form: put in the numbers of a propeller, run the page, and every result and plot below is computed for it.
%[text:tableOfContents]{"heading":"Contents"}
%%
%[text] ## 1. Conventions
%[text] The unit vector $ \\hat{a} $ points along the thrust axis, upwards in hover. $ V\_c > 0 $ is a climb, that is a motion of the hub along $ \\hat{a} $ through the air; a turn of the body adds to the velocity of the hub. The sense of rotation is $ s = 1 $ for counter-clockwise and $ s = -1 $ for clockwise, seen from above. Speeds are often divided by the speed of the blade tip $ \\omega R $; the results are the ratios $ \\mu $, $ \\lambda $ and $ \\lambda\_c $.
%[text:table]
%[text] | Symbol | Meaning | Unit |
%[text] | --- | --- | --- |
%[text] | $ T $, $ Q $ | thrust and torque of one rotor | N, N m |
%[text] | $ \\omega $, $ R $ | rotor speed, radius of the propeller | rad/s, m |
%[text] | $ \\rho $, $ \\rho\_0 $ | air density, reference density | kg/m³ |
%[text] | $ A = \\pi R^2 $ | disk area | m² |
%[text] | $ v\_i $, $ v\_h $ | speed that the rotor adds to the air (induced velocity), its value in hover | m/s |
%[text] | $ \\lambda = (V\_c + v\_i)/(\\omega R) $, $ \\lambda\_c = V\_c/(\\omega R) $ | inflow ratio, climb ratio | 1 |
%[text] | $ \\mu = \|v\_\\perp\|/(\\omega R) $ | ratio of the speed in the rotor plane | 1 |
%[text] | $ \\sigma $, $ \\theta\_{75} $ | blade area over disk area, blade pitch at three quarters of the radius | 1, rad |
%[text] | $ a $, $ C\_{d0} $ | lift slope and drag coefficient of the blade | 1/rad, 1 |
%[text] | $ \\kappa $ | factor for the losses of a real, uneven inflow | 1 |
%[text:table]
%%
%[text] ## 2. Assumptions
%[text] 1. The air is incompressible, and the flow is steady at every moment.
%[text] 2. The induced velocity is the same over the whole disk; the factor $ \\kappa $ corrects the power for this.
%[text] 3. The blades are rigid, and their lift grows linearly with the angle of attack. There is no stall.
%[text] 4. The rotors do not disturb one another, and the body does not disturb the rotors. \
%%
%[text] ## 3. Parameters: the form
%[text] Replace `[]` by a number to describe a propeller. An empty field keeps the value of this project. The two coefficients of the square law come from a hover test: thrust and torque divided by the square of the speed. The speed $ \\omega\_h $ is the speed in hover.
project = home_setup();
p = propeller_data(project, ...
    R = [], ...       % m, radius
    kF = [], ...      % N s^2/rad^2, thrust in hover divided by the square of the speed
    kQ = [], ...      % N m s^2/rad^2, torque in hover divided by the square of the speed
    rho0 = [], ...    % kg/m^3, density of the air at which kF and kQ hold
    sigma = [], ...   % 1, blade area over disk area
    a = [], ...       % 1/rad, lift slope of the blade
    kappa = [], ...   % 1, loss factor of the inflow, at least 1
    omegah = []);     % rad/s, speed in hover
propeller_parameters(p)
%%
%[text] %[text:anchor:propeller] ## 4. Theory
%[text] ### 4.1 Momentum of the air
%[text] The rotor pushes air downwards. The mass flow through the disk is $ \\rho A (V\_c + v\_i) $, and far below the rotor the air has gained twice the induced velocity. Thrust is mass flow times gained speed:
%[text]{"align":"center"} $ T = 2\\,\\rho A\\,(V\_c + v\_i)\\,v\_i \\qquad (1) $
%[text] In hover, with $ V\_c = 0 $, the induced velocity follows directly:
%[text]{"align":"center"} $ v\_h = \\sqrt{\\frac{T}{2\\,\\rho A}} \\qquad (2) $
%[text] With the thrust coefficient $ C\_T = T / (\\rho A\\,(\\omega R)^2) $, and extended to a motion in the rotor plane, (1) becomes
%[text]{"align":"center"} $ C\_T = 2\\,(\\lambda - \\lambda\_c)\\,\\sqrt{\\mu^2 + \\lambda^2} \\qquad (3) $
%[text] ### 4.2 Lift of the blades
%[text] A blade element at the radius $ r $ moves with the speed $ \\omega r $. The inflow comes from above and reduces its angle of attack from $ \\theta\_{75} $ to $ \\theta\_{75} - \\lambda R / r $. The lift of all elements, added from the hub to the tip and averaged over one turn, gives a second expression for the thrust. In forward flight the speed of the element also changes with its angle in the turn, which leads to the term with $ \\mu $. The single pitch at three quarters of the radius is exact for blades without twist, and for a linear twist when $ \\mu = 0 $:
%[text]{"align":"center"} $ C\_T = \\frac{\\sigma a}{2} \\left( \\frac{\\theta\_{75}}{3} \\left( 1 + \\frac{3}{2}\\,\\mu^2 \\right) - \\frac{\\lambda}{2} \\right) \\qquad (4) $
%[text] Equations (3) and (4) together determine the two unknowns $ C\_T $ and $ \\lambda $. For a vertical climb ( $ \\mu = 0 $ ) they lead to a quadratic equation with the solution
%[text]{"align":"center"} $ \\lambda = -\\frac{1}{2}\\left( \\frac{\\sigma a}{8} - \\lambda\_c \\right) + \\sqrt{ \\frac{1}{4}\\left( \\frac{\\sigma a}{8} - \\lambda\_c \\right)^2 + \\frac{1}{4} \\frac{\\sigma a\\,\\theta\_{75}}{3} } \\qquad (5) $
%[text] In forward flight the simulation solves (3) and (4) numerically with Newton's method.
%[text] ### 4.3 Torque
%[text] The power $ Q\\,\\omega $ lifts the vehicle, accelerates the air and overcomes the drag of the blades. In forward flight the vehicle also does work against the rotor drag $ H $ of section 4.7, with the coefficient $ C\_H = H / (\\rho A\\,(\\omega R)^2) $; this part does not come from the shaft and is subtracted. The four terms appear in this order, divided by $ \\rho A\\,(\\omega R)^3 $:
%[text]{"align":"center"} $ C\_Q = \\lambda\_c\\,C\_T + \\kappa\\,(\\lambda - \\lambda\_c)\\,C\_T + \\frac{\\sigma\\,C\_{d0}}{8}\\,(1 + 4.65\\,\\mu^2) - \\mu\\,C\_H, \\qquad Q = \\rho A\\,\\omega^2 R^3\\,C\_Q \\qquad (6) $
%[text] The last term grows with $ \\mu^2 $. Its coefficient $ k\_H $ in (13) is given on its own and does not come from the blade data. If it is larger than the blade data would give, the shaft torque in fast flight comes out too small, and at a large $ \\mu $ even negative without tilt. That is then a result of the size of $ k\_H $, not a sign that the wind drives the rotor. For a $ k\_H $ several times that of a stiff blade, the torque is only a rough estimate above $ \\mu $ of about one tenth. Equations (4) and (6) are meant for $ \\mu $ up to about three tenths.
%[text] ### 4.4 Hover: the square law
%[text] In hover $ \\lambda $ and with it both coefficients are constant, so thrust and torque grow with the square of the speed:
%[text]{"align":"center"} $ T = k\_F\\,\\omega^2, \\qquad Q = k\_Q\\,\\omega^2 \\qquad (7) $
%[text] Here $ k\_F = C\_T\\,\\rho\_0 \\pi R^4 $ and $ k\_Q = C\_Q\\,\\rho\_0 \\pi R^5 $. The two constants are easy to measure; the pitch $ \\theta\_{75} $ and the drag $ C\_{d0} $ are not, so they are computed backwards from (2), (4) and (6). Hence the square law and the blade theory agree in hover at the density $ \\rho\_0 $.
%[text] The figure of merit compares the least possible power of a rotor with the real one. It lies below one for every propeller:
%[text]{"align":"center"} $ FM = \\frac{T\\,v\_h}{Q\\,\\omega} \\qquad (8) $
%[text] ### 4.5 One climb curve for all propellers
%[text] In a climb the thrust is best compared with its value $ T\_h $ in hover at the same rotor speed. Equations (3) and (4) then contain the propeller only through one number, the climb number
%[text]{"align":"center"} $ q\_h = \\frac{\\sigma a}{8\\,\\lambda\_h}, \\qquad \\lambda\_h = \\frac{v\_h}{\\omega R} \\qquad (9) $
%[text] With $ w = V\_c / v\_h $, the thrust in a climb is
%[text]{"align":"center"} $ \\frac{T}{T\_h} = 1 - q\_h\\,(u - 1), \\qquad u = \\frac{w - q\_h}{2} + \\sqrt{\\frac{(w - q\_h)^2}{4} + 1 + q\_h} \\qquad (10) $
%[text] For a slow climb the thrust falls in proportion to the climb speed. The rotor therefore damps vertical motion:
%[text]{"align":"center"} $ -\\frac{dT}{dV\_c} = \\frac{T\_h}{v\_h}\\,\\frac{q\_h}{2 + q\_h} \\qquad (11) $
propeller_universal(p)
%[text] **Figure 1.** Thrust in a climb at constant rotor speed, equation (10), for three climb numbers and for the propeller of the form. A large $ q\_h $ means much blade area for the thrust; such a propeller loses more thrust in a climb.
%[text] ### 4.6 Measured tables
%[text] Measured coefficients are usually given over the advance ratio $ J $, the way per turn in units of the diameter $ D $. With $ n = \\omega / 2\\pi $ turns per second:
%[text]{"align":"center"} $ J = \\frac{V\_c}{n D}, \\qquad T = C\_T^{\*}(J)\\,\\rho\\,n^2 D^4, \\qquad Q = \\frac{C\_P^{\*}(J)}{2\\pi}\\,\\rho\\,n^2 D^5 \\qquad (12) $
%[text] The star marks that these coefficients are scaled with $ n D $ and not with $ \\omega R $. Without measured tables, the coefficients follow from (3) to (6).
%[text] ### 4.7 Forward flight
%[text] In forward flight the advancing blade meets the air faster than the retreating one. The rotor then feels a drag $ \\vec{H} $ against the motion and a rolling moment $ \\vec{M}\_{roll} $, both proportional to the velocity $ \\vec{v}\_\\perp $ of the hub through the air, in the rotor plane:
%[text]{"align":"center"} $ \\vec{H} = -k\_H\\,\\omega\\,\\vec{v}\_\\perp, \\qquad \\vec{M}\_{roll} = -s\\,k\_{roll}\\,\\omega\\,\\vec{v}\_\\perp \\qquad (13) $
%[text] The coefficients $ k\_H $ and $ k\_{roll} $ belong to the product of rotor speed and air speed, not to the square of the rotor speed as $ k\_F $ and $ k\_Q $. At equal speeds the rolling moments of rotors with opposite rotation cancel; the drag forces add.
%[text] ### 4.8 Near the ground
%[text] The ground slows the downwash, so the same power gives more thrust. The ground can be replaced by a mirrored rotor below it. For a hub at the height $ h\_r $, at constant induced power and with a pitch that may change, this gives
%[text]{"align":"center"} $ \\frac{T}{T\_\\infty} = \\frac{1}{1 - \\left( R/(4 h\_r) \\right)^2} \\qquad (14) $
%[text] The formula fails very close to the ground, so $ h\_r $ is not taken below half a radius. Between four and eight radii the gain, which is then below half a percent, is faded out to zero. The program applies the factor at constant rotor speed. There blade-element theory gives a smaller gain than (14) for a climb number $ q\_h $ below about two, and the result is an upper estimate; for a larger $ q\_h $ the gain can be larger than (14).
%[text] ### 4.9 Descent
%[text] A rotor that descends about as fast as its own downwash sinks into a ring vortex. Momentum theory loses its meaning for every descent slower than $ 2\\,v\_h $, because the air no longer flows through the disk in one direction. Experience shows that its results stay usable in a slow descent down to about $ -v\_h/2 $. The results are therefore not valid in the range
%[text]{"align":"center"} $ -2\\,v\_h \< V\_c \< -\\frac{v\_h}{2} \\qquad (15) $
%[text] ### 4.10 Force and moment on the body
%[text] The body feels the thrust, the drag and, against the rotation, the torque of the propeller. A rotor is also a gyroscope with the angular momentum $ s J\_r \\omega\\,\\hat{a} $. When its speed changes or the body turns with the angular velocity $ \\vec{\\omega}\_b $, the change of this momentum acts on the body:
%[text]{"align":"center"} $ \\vec{F} = T\\,\\hat{a} + \\vec{H} + \\vec{F}\_u \\qquad (16) $
%[text]{"align":"center"} $ \\vec{M} = -s\\,Q\\,\\hat{a} + \\vec{M}\_{roll} - s\\,J\_r \\left( \\dot{\\omega}\\,\\hat{a} + \\omega\\,\\vec{\\omega}\_b \\times \\hat{a} \\right) \\qquad (17) $
%[text] The force $ \\vec{F}\_u $ comes from a propeller mass $ m\_p $ whose centre lies the distance $ e $ off the axis. It has the magnitude $ m\_p\\,e\\,\\omega^2 $, turns with the rotor and makes the vehicle vibrate.
%%
%[text] ## 5. Results for the propeller of the form
propeller_character(p)
%[text] Two checks show whether the parameters fit together. The figure of merit is around one half for small propellers and rises to about three quarters for large rotors; a value above that suggests wrong coefficients. The tip should stay well below the speed of sound, or the first assumption fails.
%%
%[text] ## 6. Experiments
%[text] The theory curves use the equations above and the values of the form. The circles are results of the simulation model. An agreement shows that the program solves the equations correctly; none of the experiments is a measurement.
%[text] ### 6.1 Hover
%[text] Thrust and torque over the rotor speed: equation (7) and the blade theory of the model.
hovering = propeller_hover(p);
%[text] The square law and the blade theory give the same values, because pitch and drag were computed from hover. Four times the thrust needs twice the speed.
%%
%[text] ### 6.2 Vertical climb
%[text] The rotor keeps its hover speed while the vehicle climbs at up to about the induced velocity $ v\_h $ and somewhat beyond. The curve is equation (5) put into (4); the model finds the inflow with Newton's method.
climbing = propeller_climb(p);
%[text] The thrust falls as the climb gets faster, because the inflow reduces the angle of attack of the blades. The slope at $ V\_c = 0 $ is (11). The square law does not contain the effect.
%%
%[text] ### 6.3 Ground effect
%[text] The thrust factor over the height of the hub, in radii: equation (14) and the model.
ground = propeller_ground_effect(p);
%[text] The gain is large only below about one radius. A vehicle that hovers at a constant rotor speed therefore floats just before it touches the ground.
%%
%[text] ## 7. Range of validity
%[text] The theory holds for hover, climb, slow descent and moderate forward flight. Hover is as accurate as the two measured coefficients. The loss of thrust in a climb depends on $ \\sigma $ and $ a $ through (9), so estimated blade data give an estimate. The coefficients $ k\_H $ and $ k\_{roll} $ of forward flight have to be measured. The theory does not cover the ring vortex, the influence of one rotor on another, or the bending of the blades.
%%
%[text] ## Appendix: where the equations are in the program
%[text:table]
%[text] | Equations | Block of the model | Function |
%[text] | --- | --- | --- |
%[text] | (3) to (7), (13) | `vehicle/physics/rotor_group/propeller_aero` | [propellerStep](matlab:open_project_file('src/+propulsion/propellerStep.m')), [bemtInflow](matlab:open_project_file('src/+propulsion/bemtInflow.m')), [bemtCoefficients](matlab:open_project_file('src/+propulsion/bemtCoefficients.m')) |
%[text] | (12) | the same | [propellerThrustTorque](matlab:open_project_file('src/+propulsion/propellerThrustTorque.m')) |
%[text] | pitch and drag from hover | computed once | [bemtCalibration](matlab:open_project_file('src/+propulsion/bemtCalibration.m')) |
%[text] | (14) | `vehicle/physics/rotor_group/ground_effect` | [groundEffectFactor](matlab:open_project_file('src/+propulsion/groundEffectFactor.m')) |
%[text] | (2), (15) | `vehicle/physics/rotor_group/vortex_ring` | [inVortexRing](matlab:open_project_file('src/+propulsion/inVortexRing.m')) |
%[text] | force of the imbalance | `vehicle/physics/rotor_group/imbalance` | [imbalanceForce](matlab:open_project_file('src/+propulsion/imbalanceForce.m')) |
%[text] | (16), (17) | `vehicle/physics/rotor_group/hub_wrench` | [hubWrench](matlab:open_project_file('src/+propulsion/hubWrench.m')) |
%[text:table]
%[text] The program has four levels of the propeller. Level gzHover uses (7) only; gzFull adds (13), without the sign $ s $ of the rolling moment; bemt uses (3) to (6) and (13); advanceRatioTable uses (12) and (13). Thrust and torque of bemt and advanceRatioTable follow the air density, except the part $ k\_H\\,v\_\\perp^2 $ of the torque at bemt, which is the last term of (6). The square law (7) of gzHover and gzFull and the coefficients of (13) do not follow it; they hold at the density $ \\rho\_0 $. Only bemt takes the work of the drag (13) off the torque; the other levels with this drag do not balance its power, and bemt does so for equal rotors, without scatter factors on thrust and torque. Level bemt reports its results as not valid for every descent faster than $ v\_h/2 $. The effects of the ground, of the imbalance and the warning (15) for the other levels have their own switches.

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"inline"}
%---
