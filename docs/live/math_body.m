%[text] # Motion of the rigid body and contact with the ground
%[text] Forces and moments set the vehicle in motion. This chapter collects them, derives the equations of motion of a rigid body and adds the forces of the ground on the landing gear. Section 3 is a form: put in the numbers of a vehicle, run the page, and every result and plot below is computed for it.
%[text:tableOfContents]{"heading":"Contents"}
%%
%[text] ## 1. Conventions
%[text] The world frame points north, east and down, so a height above the ground is a negative $ z $. The body frame has its origin in the centre of mass and points forward, right and down. The rotation matrix $ R $ turns vectors from the body frame into the world frame. Position and velocity are written in the world frame; angular velocity, forces and moments on the body in the body frame.
%[text:table]
%[text] | Symbol | Meaning | Unit |
%[text] | --- | --- | --- |
%[text] | $ \\vec{p} $, $ \\vec{v} $ | position and velocity, world frame | m, m/s |
%[text] | $ q $, $ R $ | attitude as unit quaternion and as rotation matrix | 1 |
%[text] | $ \\vec{\\omega}\_b $ | angular velocity, body frame | rad/s |
%[text] | $ \\vec{F} $, $ \\vec{\\tau} $ | sum of the forces without gravity, sum of the moments, body frame | N, N m |
%[text] | $ \\hat{e}\_z $ | unit vector along the down axis of the world | 1 |
%[text] | $ m $, $ I $, $ g $ | mass, inertia matrix, gravity | kg, kg m², m/s² |
%[text] | $ n $, $ \\vec{r}\_j $ | number of feet, position of foot $ j $ in the body frame | 1, m |
%[text] | $ k $, $ c $ | stiffness and damping of one foot | N/m, N s/m |
%[text] | $ \\mu $ | friction coefficient | 1 |
%[text:table]
%%
%[text] ## 2. Assumptions
%[text] 1. The vehicle is rigid, and its mass and inertia are constant.
%[text] 2. The earth is flat and does not turn; gravity is constant.
%[text] 3. The ground is flat and level. It touches the vehicle only at the feet.
%[text] 4. A foot acts like a spring with a damper, and it slides with dry friction. There is no static friction: under a lasting side force a standing vehicle creeps slowly. \
%%
%[text] ## 3. Parameters: the form
%[text] Replace `[]` by a number to describe a vehicle. An empty field keeps the value of this project. The three moments of inertia hold for the forward, right and down axis.
project = home_setup();
p = body_data(project, ...
    m = [], ...      % kg, mass
    Ixx = [], ...    % kg m^2, moment of inertia, forward axis
    Iyy = [], ...    % kg m^2, moment of inertia, right axis
    Izz = [], ...    % kg m^2, moment of inertia, down axis
    g = [], ...      % m/s^2, gravity
    k = [], ...      % N/m, stiffness of one foot
    c = [], ...      % N s/m, damping of one foot
    mu = []);        % 1, friction coefficient
body_parameters(p)
%%
%[text] ## 4. Theory
%[text] ### 4.1 Sum of the forces and moments
%[text] Rotor $ i $ sits at $ \\vec{r}\_i $ and passes the force $ \\vec{F}\_i $ and the moment $ \\vec{M}\_i $ to the body. With the drag of the airframe (index $ a $) and an external push (index $ e $) the sums are
%[text]{"align":"center"} $ \\vec{F} = \\vec{F}\_a + \\vec{F}\_e + \\sum\_i \\vec{F}\_i, \\qquad \\vec{\\tau} = \\vec{\\tau}\_a + \\vec{\\tau}\_e + \\sum\_i \\left( \\vec{r}\_i \\times \\vec{F}\_i + \\vec{M}\_i \\right) \\qquad (1) $
%[text] ### 4.2 Translation
%[text] The centre of mass moves as if all mass and all forces were there:
%[text]{"align":"center"} $ \\dot{\\vec{p}} = \\vec{v}, \\qquad \\dot{\\vec{v}} = g\\,\\hat{e}\_z + \\frac{1}{m}\\,R\\,\\vec{F} \\qquad (2) $
%[text] A multicopter can push only along its own thrust axis. It has to tilt to move sideways: if the thrust just carries the weight and the vehicle rolls by $ \\varphi $, it accelerates by
%[text]{"align":"center"} $ \\dot{v}\_{side} = g\\,\\sin\\varphi, \\qquad \\dot{v}\_{down} = g\\,(1 - \\cos\\varphi) \\qquad (3) $
%[text] Mass and thrust have dropped out; every vehicle that hovers behaves like this.
%[text] %[text:anchor:rigid_body] ### 4.3 Rotation
%[text] The angular momentum $ I\\,\\vec{\\omega}\_b $ changes with the moment. Written in the turning body frame, the change contains a second term:
%[text]{"align":"center"} $ I\\,\\dot{\\vec{\\omega}}\_b = \\vec{\\tau} - \\vec{\\omega}\_b \\times I\\,\\vec{\\omega}\_b \\qquad (4) $
%[text] The product couples the three axes when the vehicle turns about more than one of them. The attitude follows from the angular velocity by the quaternion equation
%[text]{"align":"center"} $ \\dot{q} = \\frac{1}{2}\\,q \\otimes (0,\\;\\vec{\\omega}\_b) \\qquad (5) $
%[text] Without a moment, the angular momentum in the world frame and the energy of the rotation stay constant, although the angular velocity itself may change all the time:
%[text]{"align":"center"} $ \\vec{L} = R\\,I\\,\\vec{\\omega}\_b = \\mathrm{const}, \\qquad E = \\frac{1}{2}\\,\\vec{\\omega}\_b^T I\\,\\vec{\\omega}\_b = \\mathrm{const} \\qquad (6) $
%[text] %[text:anchor:contact] ### 4.4 Ground contact
%[text] Foot $ j $ is the depth $ d\_j $ below the ground, which lies at $ z\_g $, and moves with the velocity $ \\vec{v}\_j $:
%[text]{"align":"center"} $ d\_j = z + \\left( R\\,\\vec{r}\_j \\right)\_z - z\_g, \\qquad \\vec{v}\_j = \\vec{v} + R\\,(\\vec{\\omega}\_b \\times \\vec{r}\_j) \\qquad (7) $
%[text] The ground pushes up with $ N\_j $ and never pulls. The factor $ S $ rises smoothly from zero to one over a small depth $ d\_0 $, so that the damping force does not jump at touchdown:
%[text]{"align":"center"} $ N\_j = \\max\\left( 0,\\; k\\,d\_j + c\\,S(d\_j)\\,v\_{j,z} \\right), \\qquad S = \\xi^2\\,(3 - 2\\xi), \\quad \\xi = \\min\\left( \\frac{d\_j}{d\_0},\\,1 \\right) \\qquad (8) $
%[text] Friction acts against the sliding velocity $ \\vec{u}\_j $, the horizontal part of $ \\vec{v}\_j $. The small speed $ v\_s $ makes it smooth around zero:
%[text]{"align":"center"} $ \\vec{f}\_j = -\\mu\\,N\_j\\,\\frac{\\vec{u}\_j}{\\sqrt{\|\\vec{u}\_j\|^2 + v\_s^2}} \\qquad (9) $
%[text] Equations (8) and (9) hold for a foot below the ground, $ d\_j > 0 $; a foot above it feels no force. Turned into the body frame, the force of the ground $ R^T (f\_{j,x},\\,f\_{j,y},\\,-N\_j) $ and its moment about the centre of mass, with the lever arm $ \\vec{r}\_j $, are added to the sums (1).
%[text] ### 4.5 Two numbers describe the landing gear
%[text] With all feet on the ground, the vertical motion is that of one mass on $ n $ springs. Its behaviour is given by the natural frequency and the damping ratio:
%[text]{"align":"center"} $ \\omega\_c = \\sqrt{\\frac{n\\,k}{m}}, \\qquad \\zeta = \\frac{n\\,c}{2\\,\\sqrt{n\\,k\\,m}} \\qquad (10) $
%[text] At rest the springs carry the weight at the depth
%[text]{"align":"center"} $ d\_{rest} = \\frac{m\\,g}{n\\,k} = \\frac{g}{\\omega\_c^2} \\qquad (11) $
%[text] A vehicle that falls from the height $ h $ presses the springs far deeper. Without damping, the balance of energy gives the largest force compared with the weight:
%[text]{"align":"center"} $ \\frac{N\_{max}}{m\\,g} = 1 + \\sqrt{1 + \\frac{2\\,h}{d\_{rest}}} \\qquad (12) $
%[text] A stiff landing gear therefore causes hard impacts even from small heights. Damping lets the vehicle come to rest. It also changes the peak: strong damping makes it larger than (12), because the damping force adds to that of the springs.
%[text] ### 4.6 Sliding
%[text] A vehicle that slides on level ground carries its weight on the feet, so friction slows it down by $ \\mu g $, whatever its mass is, as long as it is much faster than $ v\_s $. From the speed $ v\_0 $ it stops after
%[text]{"align":"center"} $ t\_{stop} = \\frac{v\_0}{\\mu\\,g} \\qquad (13) $
%[text] Friction acts below the centre of mass and tries to tip the vehicle over. With the centre of mass at the height $ h\_c $ above the feet and the distance $ b $ from it to the line through the front feet, a vehicle with two rows of feet that slides at a right angle to this line stays on all feet while
%[text]{"align":"center"} $ \\mu\\,h\_c \< b \\qquad (14) $
%%
%[text] ## 5. Results for the vehicle of the form
body_character(p)
%[text] The simulation advances in steps $ \\Delta t $. It can follow the springs only if $ \\omega\_c\\,\\Delta t $ is well below one, and the dampers only if $ 2\\,\\zeta\\,\\omega\_c\\,\\Delta t $ is too. The smoothed friction (9) acts like a damper at small speeds and needs $ \\mu g\\,\\Delta t/v\_s $ well below one; together with roll and pitch it can be the strictest of the three. The tipping ratio $ \\mu h\_c / b $ should lie below one, otherwise the vehicle falls over when it slides.
%%
%[text] ## 6. Experiments
%[text] The simulation solves (2), (4) and (5) with the Runge-Kutta method of fourth order and computes the ground forces (7) to (9) anew at each of its four stages. The forces and moments of the rotors and the drag of the air are held in the body frame during a step. The theory curves come from the equations named in each experiment. An agreement shows that the program solves the equations correctly; it is not a measurement.
%[text] ### 6.1 Tilt and sideways motion
%[text] The thrust carries the weight. A moment about the forward axis acts for a short time and then in the opposite direction for the same time, so that the vehicle ends at a constant roll angle. The size of the moment is chosen for the same angle with every inertia. Theory: (4) for one axis, integrated twice, and (3).
tilt = body_tilt(p);
%[text] The rate rises and falls in a straight line. The sideways speed keeps growing at a constant angle, and the vehicle slowly sinks because the thrust is no longer vertical.
%%
%[text] ### 6.2 Free rotation
%[text] The vehicle turns about all three axes without any moment. Left: the angular velocity in the body frame. Right: the angular momentum in the world frame, divided by its initial magnitude. By (6) the lines on the right have to be horizontal.
free = body_free_rotation(p);
%[text] Unless all moments of inertia are equal, the angular velocity changes although no moment acts; this is the coupling in (4). The angular momentum does not change.
%%
%[text] ### 6.3 Fall onto the ground
%[text] The vehicle falls from a height of twenty times $ d\_{rest} $ without thrust. The theory curve is the vertical motion of one mass on $ n $ springs with (8), solved by a different method with its own step size. The dashed line is the peak (12) without damping.
fall = body_fall(p);
%[text] At touchdown the force is several times the weight. In the end it equals the weight, and the depth is $ d\_{rest} $.
%%
%[text] ### 6.4 Sliding to rest
%[text] The vehicle stands on the ground and starts with a horizontal speed. The theory line is the constant deceleration $ \\mu g $ of (13).
slide = body_slide(p);
%[text] The speed falls in a straight line. Just before the end, the smooth friction law (9) rounds off the corner.
%%
%[text] ## 7. Range of validity
%[text] The equations of motion are exact for a rigid body. Arms that bend, moving loads and the elastic parts of a real landing gear are not covered. The springs and dampers of the ground are a substitute for a hard contact: their stiffness is chosen so that the depth stays small and the simulation stays stable, not from a measurement. Peak forces at touchdown are therefore only a rough guide, while the force at rest and the sliding distance do not depend on the stiffness. The depth at rest does, by (11).
%%
%[text] ## Appendix: where the equations are in the program
%[text:table]
%[text] | Equations | Block of the model | Function |
%[text] | --- | --- | --- |
%[text] | (1) | `vehicle/physics/wrench_sum` | [wrenchSum](matlab:open_project_file('src/+plant/wrenchSum.m')) |
%[text] | external push in (1) | `scenario/push_events/external_wrench_events` | [externalWrench](matlab:open_project_file('src/+plant/externalWrench.m')) |
%[text] | (2), (4), (5) | `vehicle/physics/rigid_body` | [rigidBodyStep](matlab:open_project_file('src/+plant/rigidBodyStep.m')), [rk4Step](matlab:open_project_file('src/+plant/rk4Step.m')) |
%[text] | (7) to (9) | the same | [contactWrench](matlab:open_project_file('src/+plant/contactWrench.m')) |
%[text] | (11) | computed once | [groundRestState](matlab:open_project_file('src/+plant/groundRestState.m')) |
%[text] | state and acceleration for the log | `vehicle/wind_and_truth/truth_publisher` | [truthPublisher](matlab:open_project_file('src/+plant/truthPublisher.m')) |
%[text:table]
%[text] An external push is active from its start step up to, but not including, its end step.

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"inline"}
%---
